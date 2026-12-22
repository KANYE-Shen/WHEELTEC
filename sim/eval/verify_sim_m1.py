#!/usr/bin/env python3
"""Run from a sourced Humble shell in WSL2. Each tier owns its launch process group."""
from collections import defaultdict
import json
from math import asin, atan2, cos, hypot, pi, radians, sin, tan
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

SIM = Path(__file__).resolve().parents[1]
TIERS = ('tier1_thin_legs', 'tier2_floor_clutter', 'tier3_dynamic_humans', 'tier4_extreme_lab')
DEPTH = '/camera/depth/image_raw'
COLOR = '/camera/color/image_raw'
INFO = '/camera/depth/camera_info'
RAW = '/sim/camera/depth_image'
BOXES = '/perception/person_boxes'
OPTICAL = 'camera_depth_optical_frame'


def stamp(t):
    return round(t.sec + t.nanosec*1e-9, 9)


def nearest(samples, t, tolerance):
    key = min(samples, key=lambda k: abs(k-t))
    return samples[key] if abs(key-t) <= tolerance else None


class Capture(Node):
    def __init__(self):
        super().__init__('verify_sim_m1')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.now = 0.
        self.times = defaultdict(list)
        self.scans, self.depths, self.raw, self.poses, self.boxes = {}, {}, {}, {}, {}
        self.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/simulation/dynamic_poses', self.pose, 10)
        self.create_subscription(String, BOXES, self.detections, 10)
        for name, kind in [(DEPTH, Image), (RAW, Image), (COLOR, Image), (INFO, CameraInfo),
                           ('/scan', LaserScan), ('/odom', Odometry), ('/odom_combined', Odometry),
                           ('/imu/data_raw', Imu)]:
            self.create_subscription(kind, name, lambda m, topic=name: self.sensor(topic, m), 10)

    def clock(self, msg):
        self.now = stamp(msg.clock)

    def pose(self, msg):
        # Fortress SceneBroadcaster stamps Pose_V, but the Humble bridge drops the
        # aggregate timestamp. Associate its 60 Hz model snapshots with /clock.
        self.poses[self.now] = {t.child_frame_id: (t.transform.translation.x, t.transform.translation.y)
                                for t in msg.transforms if t.child_frame_id.startswith('human_actor_')
                                or t.child_frame_id == 'mini_4wd_sim'}

    def detections(self, msg):
        data = json.loads(msg.data)
        assert (data['frame_id'], data['width'], data['height']) == (OPTICAL, 320, 240)
        for b in data['boxes']:
            assert b['label'] == 'person' and 0 < b['score'] <= 1 and .6 <= b['depth_m'] <= 4.5
            assert all(type(b[key]) is int for key in ('u1', 'u2', 'v1', 'v2'))
            assert 0 <= b['u1'] < b['u2'] < 320 and 0 <= b['v1'] < b['v2'] < 240
        self.boxes[round(data['stamp'], 9)] = data['boxes']

    def sensor(self, topic, msg):
        t = stamp(msg.header.stamp)
        self.times[topic].append(t)
        frame = msg.header.frame_id
        if topic == '/scan':
            assert frame == 'laser' and len(msg.ranges) == 540
            self.angle = msg.angle_min + np.arange(540)*msg.angle_increment
            assert np.allclose(self.angle[[0, -1]], [-pi, pi], atol=1e-6)
            ranges = np.frombuffer(msg.ranges, np.float32)
            blind = self.angle >= radians(150)
            assert np.array_equal(np.isnan(ranges), blind), 'wrong blind sector'
            assert np.count_nonzero(np.isfinite(ranges) & (ranges > .3)) > 400, 'saturated scan'
            self.scans[t] = ranges
        elif topic in (DEPTH, RAW):
            assert (msg.width, msg.height) == (320, 240)
            if topic == RAW:
                assert msg.encoding == '32FC1'
                self.raw[t] = np.frombuffer(msg.data, np.float32).reshape(240, 320)
            else:
                assert (msg.encoding, frame, msg.step) == ('16UC1', OPTICAL, 640)
                mm = np.frombuffer(msg.data, np.uint16).reshape(240, 320)
                assert np.all((mm == 0) | ((mm >= 600) & (mm <= 4500))) and mm.any()
                self.depths[t] = mm
        elif topic == INFO:
            assert (msg.width, msg.height, frame) == (320, 240, OPTICAL)
            self.f, self.cx, self.cy = msg.k[0], msg.k[2], msg.k[5]
            assert np.allclose([self.f, msg.k[4]], 160/tan(1.01927/2), atol=.01)
        elif topic == COLOR:
            assert (msg.width, msg.height, frame) == (640, 480, 'camera_color_optical_frame')
            assert msg.encoding in ('rgb8', 'bgr8') and len(msg.data) == 640*480*3
        elif topic == '/imu/data_raw':
            assert frame == 'gyro_link' and np.isfinite(msg.angular_velocity.z)
            assert msg.orientation_covariance[8] == msg.angular_velocity_covariance[8] == 1e-4
        else:
            assert (frame, msg.child_frame_id) == ('odom_combined', 'base_footprint')
            p = msg.pose.pose.position
            assert np.isfinite([p.x, p.y, msg.twist.twist.angular.z]).all()
            if topic == '/odom':
                assert msg.twist.covariance[35] == .5

    def health(self, pitch):
        rates = []
        for topic, hz in [('/scan', 10), (DEPTH, 15), (COLOR, 15), (INFO, 15),
                          ('/odom', 30), ('/imu/data_raw', 50), ('/odom_combined', 30)]:
            times = np.asarray(self.times[topic])
            times = times[times >= 1.]
            assert times.size and times[0] < 1.5 and times[-1] > self.now-.45, f'stale {topic}'
            rate = (len(times)-1)/(times[-1]-times[0])
            assert .90*hz <= rate <= 1.1*hz, f'{topic} {rate:.2f} Hz'
            rates.append(f'{rate:.2f}')
        for frame, xyz in [('base_link', [0, 0, .0682]), ('laser', [.03163, .00009, .16112]),
                           (OPTICAL, [.10709, .00032, .1449]), ('camera_color_optical_frame', [.10709, .00032, .1449]),
                           ('gyro_link', [0, 0, .0682])]:
            tf = self.tf.lookup_transform('odom_combined', frame, rclpy.time.Time())
            assert stamp(tf.header.stamp) > self.now-.45
            v = self.tf.lookup_transform('base_footprint', frame, rclpy.time.Time()).transform.translation
            assert np.allclose([v.x, v.y, v.z], xyz, atol=1e-6)
        q = self.tf.lookup_transform('base_link', 'camera_link', rclpy.time.Time()).transform.rotation
        assert abs(q.y-sin(pitch/2)) < 1e-6
        pairs = self.raw.keys() & self.depths.keys()
        assert len(pairs) >= 120, f'only {len(pairs)} paired depth frames'
        for t in pairs:
            z = self.raw[t]
            assert np.array_equal(self.depths[t] > 0, (z >= .60) & (z <= 4.50)), 'Astra cutoffs'
        assert len(self.depths.keys() & self.boxes.keys()) >= 120, 'box timestamps'
        print(f'  {self.now:.2f}s  Hz={"/".join(rates)}  depth pairs={len(pairs)}  TF OK')

    def floor(self, meta):
        t = min(self.depths.keys() & self.raw.keys(), key=lambda t: abs(t-6))
        mm = self.depths[t]
        near = (self.raw[t] > 0) & (self.raw[t] < .6)
        assert near.any() and not mm[near].any(), 'near-field masking'
        ranges = nearest(self.scans, t, .06)
        assert ranges is not None
        x0, y0 = self.poses[min(self.poses, key=lambda k: abs(k-t))]['mini_4wd_sim']
        # Back-project above-floor pixels and independently intersect the horizontal
        # rays with each item's footprint. A wall beyond the rear face is a miss.
        row, col = np.indices(mm.shape)
        d = mm*.001
        x = x0+.10709+d
        y = y0+.00032+(self.cx-col)*d/self.f
        z = .1449+(self.cy-row)*d/self.f
        found = []
        for obj in meta['clutter']:
            assert obj['h'] < .15
            dx = obj['x']-x0-.03163
            if dx <= 0:
                continue
            pixels = ((abs(x-obj['x']) < obj['sx']/2+.025) & (abs(y-obj['y']) < obj['sy']/2+.015)
                      & (z > .035) & (z < obj['h']+.012) & (d > 0))
            if pixels.sum() < 30:
                continue
            beams = (np.cos(self.angle) > 0) & (abs(y0+.00009+np.tan(self.angle)*dx-obj['y']) < obj['sy']*.45)
            assert beams.sum() >= 2
            beyond = ranges[beams]*np.cos(self.angle[beams]) - (dx+obj['sx']/2)
            assert np.isfinite(beyond).all() and beyond.min() > .1, obj['name']
            found.append(f"{obj['name']}={pixels.sum()}px/{beams.sum()} rays beyond")
        assert len(found) >= 3, found
        print(f'  floor @{t:.3f}s  near masked={near.sum()}px  ' + ', '.join(found))

    def humans(self, meta, pitch):
        # Independent oracle: center-plane ray/circle intersections at shin height,
        # a depth patch across the legs and analytic tangent angles for the box.
        assert len(meta['actors']) == 3
        for t in self.boxes.keys() & self.depths.keys():
            for b in self.boxes[t]:
                roi = self.depths[t][b['v1']:b['v2']+1, b['u1']:b['u2']+1]
                assert np.count_nonzero(abs(roi*.001-b['depth_m']) < .14) >= 4, (t, b)
        for actor in meta['actors']:
            name = actor['name']
            track = np.array([p[name] for p in self.poses.values() if name in p])
            travel = np.linalg.norm(np.ptp(track, axis=0))
            assert travel > 1., f'{name} travel={travel}'
            matched, errors = [], []
            for t, mm in self.depths.items():
                poses = nearest(self.poses, t, .045)
                scan = nearest(self.scans, t, .055)
                if not poses or name not in poses or scan is None or t not in self.boxes:
                    continue
                dx, dy = np.subtract(poses[name], poses['mini_4wd_sim'])
                x, y = dx-.10709, dy-.00032
                if x <= .6 or abs(y/x) > .50:
                    continue
                lx, ly = dx-.03163, dy-.00009
                lateral = ly*np.cos(self.angle)-lx*np.sin(self.angle)
                along = lx*np.cos(self.angle)+ly*np.sin(self.angle)
                rays = (abs(lateral) < .14) & (along > 0)
                expected = along[rays]-np.sqrt(.20**2-lateral[rays]**2)
                if np.count_nonzero(abs(scan[rays]-expected) < .085) < 3:
                    continue
                u = round(self.cx-self.f*y/(x*cos(pitch)))
                v = round(self.cy-self.f*tan(pitch))
                surface = (x-.20*x/hypot(x, y))*cos(pitch)
                patch = mm[v-4:v+5, u-3:u+4]*.001
                if np.count_nonzero(abs(patch-surface) < .09) < 36:
                    continue
                theta, width = atan2(y, x), asin(.24/hypot(x, y))
                left = max(0, self.cx-self.f*tan(theta+width))
                right = min(319, self.cx-self.f*tan(theta-width))
                bottom = self.cy+self.f*tan(atan2(.1449, x-.24)-pitch)
                for b in self.boxes[t]:
                    err = abs(b['depth_m']-np.median(patch))
                    if (b['u1'] <= u <= b['u2'] and b['v1'] == 0 and abs(b['v2']-bottom) < 5
                            and max(abs(b['u1']-left), abs(b['u2']-right)) < 14 and err < .1):
                        matched.append(poses[name])
                        errors.append(err)
                        break
            assert len(matched) >= 6 and np.linalg.norm(np.ptp(matched, axis=0)) > .25, (name, len(matched))
            print(f'  {name} travel={travel:.3f}m  joint matches={len(matched)}  '
                  f'median box-depth error={np.median(errors)*1000:.1f}mm')


def run(tier):
    meta = json.loads((SIM / 'worlds' / f'{tier}.meta.json').read_text())
    pitch = 1.5 if tier == TIERS[-1] else 0.
    cmd = ['ros2', 'launch', str(SIM / 'launch/sim_world.launch.py'), 'tier:='+tier,
           'gui:=false', 'seed:=0', f'camera_pitch_deg:={pitch}', 'skid_noise:=1.0']
    node = Capture()
    with tempfile.TemporaryFile(mode='w+') as log:
        proc = subprocess.Popen(cmd, start_new_session=True, stdout=log, stderr=subprocess.STDOUT,
                                env=dict(os.environ, IGN_PARTITION=f'm1_{os.getpid()}_{tier}'))
        try:
            deadline = time.monotonic()+90
            while node.now < 12:
                if proc.poll() is not None or time.monotonic() > deadline:
                    log.seek(0)
                    raise RuntimeError(f'{tier} stopped at {node.now}s\n{log.read()[-3500:]}')
                rclpy.spin_once(node, timeout_sec=.2)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
            node.destroy_node()
        assert proc.returncode == 0, f'launch exited {proc.returncode}'
    node.health(radians(pitch))
    if tier == TIERS[1]:
        node.floor(meta)
    if meta['actors']:
        node.humans(meta, radians(pitch))
    else:
        assert not any(node.boxes.values()), 'false positive in an empty scene'


if __name__ == '__main__':
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='77', IGN_IP='127.0.0.1')
    rclpy.init()
    try:
        print('Rates in Hz: scan/depth/color/info/wheels/IMU/EKF')
        for tier in TIERS:
            print(tier, flush=True)
            run(tier)
            print('  PASS', flush=True)
        print('4/4 tiers PASS (100%)')
    finally:
        rclpy.try_shutdown()
