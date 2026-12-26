#!/usr/bin/env python3
"""Tier 4 cold restart, scored with simulator truth only in this evaluator."""
import asyncio
import json
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import threading
import time
from urllib.request import urlopen

import cv2
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
import websockets
import yaml

import metrics
from launch_health import LaunchHealth
from verify_explore_m3 import Trial
from verify_fusion_m2 import FOOTPRINT
from verify_sim_m1 import SIM

HEADER = struct.Struct('<BIIIffff')
# Map-frame clicks in the central west aisle, SW, SE, NE and NW bays.
CLICKS = [(0.32, -.78, -1.57), (-1.08, -3.27, 0.), (4.17, -3.27, 1.57),
          (4.16, 3.27, 3.14), (-1.05, 3.27, 0.)]


def verify_map(frame, prefix, grid):
    kind, rev, w, h, res, ox, oy, yaw = HEADER.unpack_from(frame)
    assert kind == 1 and rev > 0 and (w, h) == (grid.info.width, grid.info.height)
    spec = yaml.safe_load(prefix.with_suffix('.yaml').read_text())
    np.testing.assert_allclose([res, ox, oy, yaw], [spec['resolution'], *spec['origin']], atol=1e-5)
    png = np.frombuffer(frame, np.uint8, offset=HEADER.size)
    pixels = cv2.imdecode(png, cv2.IMREAD_GRAYSCALE)
    data = np.asarray(grid.data).reshape(h, w)
    np.testing.assert_array_equal(pixels, np.where(data < 0, 127, np.rint((100-data)*2.54)))
    pgm = cv2.imread(str(prefix.with_suffix('.pgm')), 0)
    np.testing.assert_array_equal(pixels, np.where(pgm[::-1] == 205, 127, pgm[::-1]))
    # Count bytes for compact trinary JSON without building a list of cells.
    raw = len(json.dumps(data.ravel().tolist()).encode())
    print(f'  /map {w}x{h} rev={rev} PNG={png.size} JSON={raw} saved={1-png.size/raw:.3%}')
    assert png.size < .10*raw
    clearance = cv2.distanceTransform((pixels == 254).astype(np.uint8), cv2.DIST_L2, 5)*res
    for i, (x, y, _) in enumerate(CLICKS, 1):
        col, row = math.floor((x-ox)/res), math.floor((y-oy)/res)
        assert 0 <= row < h and 0 <= col < w, f'goal {i} {(x, y)} outside saved map'
        assert clearance[row, col] > .24, (
            f'goal {i} {(x, y)}: clearance {clearance[row, col]:.3f} m; need >0.24 m before navigation')


async def navigate(node, prefix, port):
    base = f'127.0.0.1:{port}'
    with urlopen('http://'+base+'/api/health', timeout=3) as response:
        assert response.status == 200 and json.load(response)['ok']
    with urlopen('http://'+base+'/', timeout=3) as response:
        assert response.status == 200 and response.read() == (SIM.parent/'web/frontend/dist/index.html').read_bytes()
    print('  health + built index.html OK')
    async with websockets.connect('ws://'+base+'/ws') as ws:
        async def send(kind, **kwargs):
            await ws.send(json.dumps(dict(type=kind, **kwargs)))

        async def receive():
            node.health.check()
            frame = await asyncio.wait_for(ws.recv(), 4)
            assert isinstance(frame, str), 'unexpected repeated map / unsolicited JPEG'
            msg = json.loads(frame)
            assert 'error' not in msg and msg['mode'] == 'localization', msg
            return msg

        frame = await asyncio.wait_for(ws.recv(), 4)
        verify_map(frame, prefix, node.grid)
        msg = await receive()
        assert len(msg['pose']) == 3 and np.isfinite(msg['pose']).all(), msg
        print('  initial TF', msg['pose'])
        for i, goal in enumerate(CLICKS + [CLICKS[-2]], 1):
            x, y, yaw = goal
            print(f'  sending {i}: {goal} sim={node.now:.2f}')
            start = node.now
            first = node.path[-1]
            planned = False
            report = start
            await send('goal', x=x, y=y, yaw=yaw)
            while True:
                msg = await receive()
                nav = msg['nav']
                assert node.now-start < 150, nav
                if nav.get('goal') != list(goal):
                    continue
                if node.now >= report:
                    print(f"    {node.now:.2f} pose={np.round(msg['pose'], 3)} world={np.round(node.path[-1], 3)} plan={len(msg['plan'])}")
                    report += 10
                if nav['status'] != 'NAVIGATING':
                    assert i <= 5 and nav['status'] == 'SUCCEEDED' and planned, nav
                    result_pose = nav.get('result_pose')
                    assert result_pose and math.isfinite(nav.get('result_time', float('nan'))), nav
                    error, truth_error = metrics.goal_errors(
                        goal, result_pose, nav['result_time'], node.path.copy(), node.meta)
                    print(f'  goal {i} SUCCEEDED map_target={goal[:2]} map_tf={result_pose[:2]} '
                          f'tf_error={error:.6f} m world_error={truth_error:.6f} m')
                    assert error < .15
                    assert truth_error < .15
                    break
                planned |= bool(msg['plan'])
                if i == 6 and math.dist(node.path[-1][:2], first[:2]) > .04 and abs(node.speed) > .02:
                    break

        sim = node.now
        await send('estop', engaged=True)
        while True:
            msg = await receive()
            assert node.now-sim <= 2, (msg['nav'], node.speed)
            if msg['estop'] and msg['nav']['status'] == 'CANCELED' and node.speed == 0:
                last = node.path[-1]
                if last[3] > sim+.25:
                    recent = np.asarray(node.path[-10:])
                    if np.ptp(recent[:, :3], axis=0).max() < .002:
                        break
        print(f'  E-stop canceled + stationary: {node.now-sim:.3f} sim s')
        await send('estop', engaged=False)
        while (await receive())['estop']:
            pass
        await send('snapshot')
        snapshot = None
        while snapshot is None:
            frame = await asyncio.wait_for(ws.recv(), 4)
            assert isinstance(frame, str), 'unexpected binary frame during snapshot'
            msg = json.loads(frame)
            assert 'error' not in msg, msg
            if 'snapshot' in msg:
                snapshot = prefix.parent / msg['snapshot']
                assert snapshot.is_file(), snapshot
        records = [json.loads(line) for line in snapshot.read_text().splitlines()]
        assert records and any(r['estop'] for r in records)
        print(f'  {snapshot.name} {snapshot.stat().st_size} bytes, {len(records)} samples')


def stage2(prefix):
    node = Trial(4)
    node.directory.rmdir()  # Use the mapping trial's directory for both stages.
    node.speed = None
    node.create_subscription(Twist, '/cmd_vel', lambda m: setattr(node, 'speed', m.linear.x), 10)
    node.create_subscription(OccupancyGrid, '/map', node.map,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    args = ['ros2', 'launch', str(SIM/'launch/sim_stack.launch.py'), 'tier:='+node.name,
            'mode:=localization', 'map_file:='+str(prefix), 'camera_pitch_error_deg:=1.5',
            'skid_noise:=1.0', 'dropout:=auto']
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    backend = [sys.executable, str(SIM.parent/'web/backend/bridge.py'), '--mode', 'localization',
               '--map-dir', str(prefix.parent), '--host', '127.0.0.1', '--port', str(port), '--use-sim-time']
    print('Stage 2', prefix, 'port', port)
    log = prefix.parent/'localization.log'
    node.health = LaunchHealth(log)
    with log.open('w') as out, (prefix.parent/'bridge.log').open('w') as web:
        stack = subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT, start_new_session=True,
                                 env=dict(os.environ, IGN_PARTITION=f'm4_{os.getpid()}'))
        try:
            bridge = subprocess.Popen(backend, stdout=web, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                deadline = time.monotonic()+100
                while (node.now < 8 or node.grid is None or not node.path or
                       'Managed nodes are active' not in log.read_text(errors='replace')):
                    node.health.check()
                    assert time.monotonic() < deadline and stack.poll() is None and bridge.poll() is None, log
                    rclpy.spin_once(node, timeout_sec=.2)
                executor = rclpy.executors.SingleThreadedExecutor()
                executor.add_node(node)
                spin = threading.Thread(target=executor.spin)
                spin.start()
                try:
                    asyncio.run(asyncio.wait_for(navigate(node, prefix, port), 1800))
                finally:
                    executor.shutdown()
                    spin.join()
                    executor.remove_node(node)
                    np.save(prefix.parent/'stage2.npy', node.path)
                    hits = metrics.report_collisions(node.path, node.meta, FOOTPRINT)
                    print(f'  Stage 2 contacts={len(hits)}/{len(node.path)} actors={len(node.walks)}')
                    if hits:
                        print('  first contact', node.path[hits[0]])
                assert not hits and len(node.walks) == 3 and all(
                    np.linalg.norm(np.ptp(w, axis=0)) > 1 for w in node.walks.values())
                node.health.check(final=True)
            finally:
                if bridge.poll() is None:
                    bridge.terminate()
                    try:
                        bridge.wait(10)
                    except subprocess.TimeoutExpired:
                        bridge.kill()
                        bridge.wait()
                try:
                    os.killpg(bridge.pid, 0)
                except ProcessLookupError:
                    print('  bridge group empty')
                else:
                    raise RuntimeError('bridge left live children')
        finally:
            try:
                node.shutdown(stack)
            finally:
                node.destroy_node()


if __name__ == '__main__':
    os.environ.update(ROS_LOCALHOST_ONLY='1', IGN_IP='127.0.0.1', ROS_DOMAIN_ID='79')
    rclpy.init()
    try:
        # The existing Tier 4 gate passes explore_timeout_s:=250.0 and checks both saves.
        mapping = Trial(4)
        mapping.prefix = mapping.directory/'lab_map'
        try:
            assert mapping.run(), 'Stage 1 failed'
        finally:
            mapping.destroy_node()
        stage2(mapping.prefix)
    finally:
        rclpy.try_shutdown()
    print('Tier 4 M4 PASS: 5/5 + E-stop + snapshot, process groups empty')
