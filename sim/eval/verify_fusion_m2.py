#!/usr/bin/env python3
"""Run after sourcing the Humble overlay. Optionally select tiers with 1 2 3."""
from collections import Counter, defaultdict
from math import atan2, cos, hypot, radians, sin
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from map_msgs.msg import OccupancyGridUpdate
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

import metrics
from verify_sim_m1 import SIM, TIERS, stamp

FOOTPRINT = [[-.150, -.118], [-.150, .119], [.146, .119], [.146, -.118]]


class Trial(Node):
    def __init__(self, tier):
        super().__init__('verify_fusion_m2_'+tier)
        self.tier = tier
        self.meta = json.loads((SIM / 'worlds' / (tier+'.meta.json')).read_text())
        self.origin = np.array(self.meta['spawn'][:2])
        self.maps, self.bodies = {}, {}
        self.stats, self.walks = defaultdict(list), defaultdict(list)
        self.observed, self.local_hits = Counter(), Counter()
        self.now = self.last_image = 0.
        self.path = []
        self.k = self.local = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.cmd = self.create_publisher(Twist, '/cmd_vel_teleop', 5)
        self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.spin_action = ActionClient(self, Spin, '/spin')
        self.manager = self.create_client(ManageLifecycleNodes, '/lifecycle_manager_nav2/manage_nodes')
        self.create_subscription(Clock, '/clock', lambda m: setattr(self, 'now', stamp(m.clock)),
                                 qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/simulation/dynamic_poses', self.poses, 10)
        self.create_subscription(CameraInfo, '/camera/depth/camera_info',
                                 lambda m: setattr(self, 'k', m.k), qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw', self.observe, qos_profile_sensor_data)
        for key in ('astra_ms', 'map_ms', 'ground_pitch_deg'):
            self.create_subscription(Float64, '/fusion/'+key,
                                     lambda m, k=key: self.stats[k].append(m.data), 50)
        for topic in ('/map_slam', '/map', '/map_unmasked'):
            self.create_subscription(OccupancyGrid, topic, lambda m, t=topic: self.grid(t, m), 5)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.costmap, 5)
        self.create_subscription(OccupancyGridUpdate, '/local_costmap/costmap_updates', self.update, 10)
        self.create_subscription(String, '/perception/person_boxes', self.boxes, 5)

    def boxes(self, msg):
        if json.loads(msg.data)['boxes']:
            self.stats['boxes'].append(self.now)

    def poses(self, msg):
        for t in msg.transforms:
            p, q = t.transform.translation, t.transform.rotation
            if t.child_frame_id == 'mini_4wd_sim':
                self.path.append((p.x, p.y, atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)), self.now))
            elif t.child_frame_id.startswith('human_actor_'):
                self.bodies[t.child_frame_id] = np.array([p.x, p.y])
                self.walks[t.child_frame_id].append([p.x, p.y])

    def grid(self, name, msg):
        # SLAM starts at the origin, worlds use the spawn offset. Never fit the map to truth.
        msg.info.origin.position.x += self.origin[0]
        msg.info.origin.position.y += self.origin[1]
        self.maps[name] = msg

    def observe(self, msg):
        # Define visibility independently from fusion using raw, measured returns.
        if self.k is None or not self.path or self.now-self.last_image < .18 or self.meta['actors']:
            return
        self.last_image = self.now
        u16 = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)
        y, x = np.nonzero((u16 >= 600) & (u16 <= 2800))
        z = u16[y, x]*.001
        side = -(x-self.k[2])*z/self.k[0] + .00032
        down = (y-self.k[5])*z/self.k[4]
        pitch = radians(1.5 if self.tier == TIERS[1] else 0.)
        ahead = z*cos(pitch)-down*sin(pitch)+.10709
        height = .1449-z*sin(pitch)-down*cos(pitch)
        valid = (height > .04) & (height < .35) & (np.hypot(ahead, side) <= 2.6)
        px, py, yaw, _ = self.path[-1]
        wx = px+cos(yaw)*ahead[valid]-sin(yaw)*side[valid]
        wy = py+sin(yaw)*ahead[valid]+cos(yaw)*side[valid]
        for obj in self.meta['clutter'] or self.meta['legs']:
            if np.count_nonzero(metrics._inside(wx, wy, obj, .018)) >= 6:
                self.observed[obj['name']] += 1

    def costmap(self, msg):
        self.local = msg
        self.humans()

    def update(self, msg):
        if self.local is None:
            return
        a = np.frombuffer(self.local.data, np.int8).reshape(self.local.info.height, -1)
        a[msg.y:msg.y+msg.height, msg.x:msg.x+msg.width] = np.frombuffer(msg.data, np.int8).reshape(msg.height, -1)
        self.humans()

    def humans(self):
        if not self.bodies or not self.path:
            return
        # Tier 3 observes from spawn. Only lethal returns on a moving body count.
        x, y, _ = metrics._cells(self.local)
        lethal = np.asarray(self.local.data).reshape(x.shape) == 100
        x, y = x[lethal]+self.origin[0], y[lethal]+self.origin[1]
        for name, body in self.bodies.items():
            if np.linalg.norm(body-self.path[-1][:2]) >= 2.:
                continue
            r = np.hypot(x-body[0], y-body[1])
            if np.count_nonzero((r >= .12) & (r <= .28)) >= 3:
                self.local_hits[name] += 1

    def until(self, done, timeout=45):
        limit = time.monotonic()+timeout
        while not done():
            if self.proc.poll() is not None or time.monotonic() > limit:
                raise RuntimeError(f'timeout or launch exit at t={self.now}, pose={self.path[-1:]}')
            rclpy.spin_once(self, timeout_sec=.15)

    def wait(self, dt):
        end = self.now+dt
        self.until(lambda: self.now >= end)

    def drive(self, v, w, duration):
        vel = Twist()
        vel.linear.x, vel.angular.z = float(v), float(w)
        end = self.now+duration
        while self.now < end:
            self.cmd.publish(vel)
            self.wait(.08)
        self.cmd.publish(Twist())
        self.wait(.35)
        print('  pose', np.round(self.path[-1], 3))

    def navigate(self, x, y, angle):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        p = goal.pose.pose
        p.position.x, p.position.y = np.array([x, y])-self.origin
        p.orientation.z, p.orientation.w = sin(angle/2), cos(angle/2)
        print('  NavigateToPose world goal', x, y)
        self.send(self.action, goal)

    def align(self, heading):
        q = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform.rotation
        goal = Spin.Goal()
        goal.target_yaw = heading - 2*atan2(q.z, q.w)
        goal.time_allowance.sec = 30
        print('  Spin', goal.target_yaw)
        self.send(self.spin_action, goal)

    def send(self, client, goal):
        sent = client.send_goal_async(goal)
        self.until(sent.done, 10)
        assert sent.result().accepted, 'goal rejected'
        result = sent.result().get_result_async()
        self.until(result.done, 65)
        print('  status', result.result().status, 'pose', np.round(self.path[-1], 3))
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED

    def recall(self, kind, score):
        objects = [o for o in self.meta[kind] if self.observed[o['name']] >= 2
                   and (kind != 'legs' or o['name'].startswith('chair'))]
        subset = {kind: objects}
        assert len(objects) >= 4, self.observed
        fused, raw = [score(self.maps[k], subset) for k in ('/map', '/map_slam')]
        print('  observed', {o['name']: self.observed[o['name']] for o in objects})
        print('  missed', [o['name'] for o in objects if not score(self.maps['/map'], {kind: [o]})])
        print(f'  {kind} fused={fused:.6f} raw={raw:.6f} n={len(objects)}')
        assert fused >= .85 and fused > raw

    def check_floor(self):
        # Measure tilt before entering the aisle, where the end wall occludes the floor.
        estimates = self.stats['ground_pitch_deg']
        assert len(estimates) >= 2
        pitch = np.median(estimates)
        tf = self.tf.lookup_transform('base_link', 'camera_link', rclpy.time.Time())
        assert abs(tf.transform.rotation.y) < 1e-6
        grid = self.maps['/map']
        x, y, occupied = metrics._cells(grid)
        # Exclude mapped fixtures including their depth noise and cell quantization.
        clear = np.hypot(x-self.origin[0], y-self.origin[1]) < 2.6
        for obj in self.meta['walls'] + self.meta['clutter'] + self.meta['legs']:
            clear &= ~metrics._inside(x, y, obj, .10)
        phantom = np.count_nonzero(occupied & clear)
        print(f'  pitch={pitch:.4f} deg nominal=0 error=1.5 phantom floor cells={phantom}')
        assert abs(pitch-1.5) < .25 and phantom == 0

    def execute(self):
        self.until(lambda: self.now > 3 and self.path and '/map' in self.maps and self.local is not None)
        self.wait(1.)
        if self.tier == TIERS[0]:
            self.drive(.19, 0, 3.6)
            self.drive(0, .45, 3.5)
            self.drive(.18, 0, 5.)
            self.drive(0, -.35, 2.2)
            self.wait(2.)
            self.recall('legs', metrics.thin_leg_recall)
        elif self.tier == TIERS[1]:
            # Inspect the low equipment on both sides of the approach before driving.
            self.drive(0, -.42, 3.)
            self.wait(1.)
            self.check_floor()
            self.align(-1.57)
            self.wait(2.5)
            self.align(-.78)
            self.navigate(-1.34, -.65, -.6)
            self.navigate(-.36, -1.08, -.6)
            self.navigate(-.22, -2.16, 0.)
            self.align(0.)
            self.navigate(.36, -2.14, -1.57)
            self.align(-1.57)
            self.navigate(.29, -2.70, -1.57)
            self.wait(1.)
            hits = metrics.check_collisions(self.path, self.meta, FOOTPRINT)
            print('  collision samples', len(hits), 'of', len(self.path))
            if hits:
                print('  first and last contact', self.path[hits[0]], self.path[hits[-1]])
            self.recall('clutter', metrics.floor_clutter_recall)
            assert not hits and self.path[-1][1] < -2.4
        else:
            self.wait(12.)
            ratio, baseline = [metrics.dynamic_ghost_ratio(self.maps[t], self.meta)
                               for t in ('/map', '/map_unmasked')]
            print(f'  ghosts={ratio:.7f} baseline={baseline:.7f}', dict(self.local_hits))
            assert len(self.walks) == 3 and len(self.stats['boxes']) >= 10
            assert all(np.linalg.norm(np.ptp(w, axis=0)) > 1 for w in self.walks.values())
            assert ratio < .02 and ratio < baseline and sum(self.local_hits.values()) >= 3
        for metric, limit in [('astra_ms', 5), ('map_ms', 10)]:
            values = self.stats[metric]
            print(f'  {metric}={np.mean(values):.5f} n={len(values)}')
            assert len(values) >= 5 and np.mean(values) < limit

    def stop(self):
        if self.manager.service_is_ready() and self.proc.poll() is None:
            request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
            future = self.manager.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=8)
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
                self.proc.wait()
        for _ in range(25):
            try:
                os.killpg(self.proc.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(.1)
        os.killpg(self.proc.pid, signal.SIGKILL)
        raise RuntimeError('launch left a live process group')


def run(tier):
    print(tier, flush=True)
    node = Trial(tier)
    args = ['ros2', 'launch', str(SIM/'launch/sim_stack.launch.py'), 'tier:='+tier,
            'camera_pitch_error_deg:='+('1.5' if tier == TIERS[1] else '0.0'),
            'unmasked_baseline:='+('true' if tier == TIERS[2] else 'false')]
    with tempfile.NamedTemporaryFile(prefix='fusion_', suffix='.log', delete=False) as log:
        print('  log', log.name, flush=True)
        node.proc = subprocess.Popen(args, start_new_session=True, stdout=log, stderr=subprocess.STDOUT,
                                     env=dict(os.environ, IGN_PARTITION=f'm2_{os.getpid()}_{tier}'))
        try:
            node.execute()
        finally:
            try:
                node.stop()
            finally:
                node.destroy_node()
        assert node.proc.returncode == 0, node.proc.returncode
        print('  PASS, process group empty', flush=True)


if __name__ == '__main__':
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='77', IGN_IP='127.0.0.1')
    rclpy.init()
    try:
        for number in sys.argv[1:] or ['1', '2', '3']:
            run(TIERS[int(number)-1])
    finally:
        rclpy.try_shutdown()
