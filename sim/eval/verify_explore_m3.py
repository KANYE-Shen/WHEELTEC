#!/usr/bin/env python3
"""Headless Stage 1 acceptance. Run in the Humble overlay, optionally with tier numbers."""
from collections import defaultdict
import json
from math import atan2
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage

import metrics
from verify_fusion_m2 import FOOTPRINT
from verify_sim_m1 import SIM, TIERS, stamp


class Trial(Node):
    def __init__(self, tier):
        super().__init__('verify_explore_m3_'+str(tier))
        self.tier = tier
        self.name = TIERS[tier-1]
        self.budget = 260 if tier == 4 else 180
        self.meta = json.loads((SIM/'worlds'/(self.name+'.meta.json')).read_text())
        self.directory = Path(tempfile.mkdtemp(prefix=self.name+'_'))
        self.prefix = self.directory/'stage1'
        self.now = self.last_status = 0.
        self.grid = None
        self.status = {}
        self.path, self.plans, self.pitch = [], [], []
        self.walks = defaultdict(list)
        self.manager = self.create_client(ManageLifecycleNodes, '/lifecycle_manager_nav2/manage_nodes')
        self.create_subscription(Clock, '/clock', lambda m: setattr(self, 'now', stamp(m.clock)),
                                 qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/simulation/dynamic_poses', self.poses, 100)
        self.create_subscription(OccupancyGrid, '/map', self.map, 5)
        self.create_subscription(String, '/explore/status', self.update, 20)
        self.create_subscription(Float64, '/explore/plan_ms', lambda m: self.plans.append(m.data), 50)
        self.create_subscription(Float64, '/fusion/ground_pitch_deg', lambda m: self.pitch.append(m.data), 50)

    def poses(self, msg):
        for t in msg.transforms:
            p, q = t.transform.translation, t.transform.rotation
            if t.child_frame_id == 'mini_4wd_sim':
                yaw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                self.path.append((p.x, p.y, yaw, stamp(t.header.stamp) or self.now))
            elif t.child_frame_id.startswith('human_actor_'):
                self.walks[t.child_frame_id].append((p.x, p.y))

    def map(self, msg):
        msg.info.origin.position.x += self.meta['spawn'][0]
        msg.info.origin.position.y += self.meta['spawn'][1]
        self.grid = msg

    def update(self, msg):
        data = json.loads(msg.data)
        if any(self.status.get(k) != data[k] for k in ('state', 'reason', 'target')):
            print(f"  {self.now:.2f} {data['state']} {data['reason']} gaze={data['gaze_count']} "
                  f"seen={data['astra_coverage_ratio']:.3f} pose={np.round(self.path[-1:], 2)} "
                  f"target={np.round(data['target'] or [], 2)}", flush=True)
        self.last_status = self.now
        self.status = data

    def score(self):
        assert self.grid is not None and self.path and self.path[-1][3] > 0
        np.save(self.directory/'trajectory.npy', self.path)
        hits = metrics.check_collisions(self.path, self.meta, FOOTPRINT)
        wall = metrics.wall_accuracy_p95(self.grid, self.meta)
        legs = metrics.thin_leg_recall(self.grid, self.meta)
        floor = metrics.floor_clutter_recall(self.grid, self.meta)
        ghosts = metrics.dynamic_ghost_ratio(self.grid, self.meta)
        pitch = np.median(self.pitch) if self.pitch else np.nan
        ms = np.mean(self.plans) if self.plans else np.nan
        print(f'  plan={ms:.3f} ms n={len(self.plans)} wall={wall:.4f} legs={legs:.4f} '
              f'floor={floor:.4f} ghosts={ghosts:.6f} pitch={pitch:.4f} contacts={len(hits)}/{len(self.path)}')
        for kind, score in [('legs', metrics.thin_leg_recall), ('clutter', metrics.floor_clutter_recall)]:
            print('  missed', kind, [o['name'] for o in self.meta[kind] if not score(self.grid, {kind: [o]})])
        if hits:
            print('  first and last contact', self.path[hits[0]], self.path[hits[-1]])
        files = [self.prefix.with_suffix('.'+ext) for ext in ('yaml', 'pgm', 'posegraph', 'data')]
        gates = dict(completed=self.status.get('state') == 'COMPLETED' and self.now <= self.budget,
                     plan=len(self.plans) >= 5 and ms < 20., gaze=self.status.get('gaze_count', 0) >= 2,
                     saved=self.status.get('saved_prefix') == str(self.prefix) and
                     all(f.is_file() and f.stat().st_size > 0 for f in files),
                     collisions=not hits, wall=wall <= (.10 if self.tier == 4 else .08))
        if self.tier != 3:
            gates['legs'] = legs >= (.90 if self.tier == 1 else .85)
        if self.tier != 1:
            gates['floor'] = floor >= (.90 if self.tier == 2 else .85)
        if self.tier == 2:
            gates['pitch'] = abs(pitch-1.5) < .25
        if self.tier >= 3:
            gates['ghosts'] = ghosts < (.005 if self.tier == 3 else .01)
            gates['walking'] = len(self.walks) == 3 and all(
                np.linalg.norm(np.ptp(w, axis=0)) > 1 for w in self.walks.values())
        failed = [k for k, ok in gates.items() if not ok]
        print('  FAIL '+str(failed) if failed else '  PASS', flush=True)
        return not failed

    def shutdown(self, proc):
        clean = False
        if rclpy.ok() and proc.poll() is None and self.manager.service_is_ready():
            req = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
            future = self.manager.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=8)
            clean = future.done() and future.result().success
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        for _ in range(25):
            try:
                os.killpg(proc.pid, 0)
            except ProcessLookupError:
                if proc.returncode == 0 or (clean and proc.returncode == 1):
                    print('  launch group empty', flush=True)
                    return
                raise RuntimeError(f'launch exited {proc.returncode}') from None
            time.sleep(.1)
        os.killpg(proc.pid, signal.SIGKILL)
        raise RuntimeError('launch left a live process group')

    def run(self):
        print(self.name, self.directory, flush=True)
        args = ['ros2', 'launch', str(SIM/'launch/sim_stack.launch.py'), 'tier:='+self.name,
                'explore:=true', 'map_save_prefix:='+str(self.prefix), 'skid_noise:=1.0', 'dropout:=auto',
                f'explore_timeout_s:={self.budget-10}.0',
                'camera_pitch_error_deg:='+('1.5' if self.tier in (2, 4) else '0.0')]
        with (self.directory/'launch.log').open('w') as log:
            proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                    env=dict(os.environ, IGN_PARTITION=f'm3_{os.getpid()}_{self.tier}'))
            try:
                end = time.monotonic()+self.budget*10
                while self.now <= self.budget and self.status.get('state') not in ('COMPLETED', 'STOPPED'):
                    if self.now-self.last_status > 10:
                        raise RuntimeError('explorer status lost')
                    if proc.poll() is not None or time.monotonic() > end:
                        raise RuntimeError(f'launch exit or wall timeout at {self.now}')
                    rclpy.spin_once(self, timeout_sec=.15)
                assert proc.poll() is None, 'mid-run launch crash'
                if 'process has died' in (self.directory/'launch.log').read_text(errors='replace'):
                    raise RuntimeError('launch child crashed during the trial')
                return self.score()
            finally:
                self.shutdown(proc)


if __name__ == '__main__':
    os.environ.update(ROS_LOCALHOST_ONLY='1', IGN_IP='127.0.0.1')
    os.environ.setdefault('ROS_DOMAIN_ID', '78')
    rclpy.init()
    passed = True
    try:
        for number in sys.argv[1:] or '1234':
            node = Trial(int(number))
            try:
                passed &= node.run()
            finally:
                node.destroy_node()
    finally:
        rclpy.try_shutdown()
    sys.exit(0 if passed else 1)
