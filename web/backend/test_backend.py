from array import array
import json
import math
import os
import shlex
import struct
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
from builtin_interfaces.msg import Time
from fastapi.testclient import TestClient
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
from sensor_msgs.msg import CompressedImage, Image
from std_srvs.srv import Trigger

from .bridge import Bridge, RosBridge, create_app
from .recorder import Recorder


def grid():
    msg = OccupancyGrid()
    pixels = np.full((160, 200), -1, np.int8)
    pixels[10:150, 20:180] = 0
    pixels[50:75, 60:100] = 100
    pixels[40, :101] = np.arange(101)
    msg.info.width, msg.info.height, msg.info.resolution = 200, 160, .05
    msg.info.origin.position.x, msg.info.origin.position.y = -3., 2.
    msg.info.origin.orientation.z = math.sin(.4)
    msg.info.origin.orientation.w = math.cos(.4)
    msg.data = array('b', pixels.ravel())
    return msg, pixels


class Deferred:
    def add_done_callback(self, callback):
        self.callback = callback


class Harness:
    command = RosBridge.command
    number = staticmethod(RosBridge.number)
    on_feedback = RosBridge.on_feedback
    on_goal_response = RosBridge.on_goal_response
    on_goal_result = RosBridge.on_goal_result

    def __init__(self, bridge):
        self.bridge = bridge
        self.teleop_pub = Mock()
        self.estop_pub = Mock()
        self.goal_handle = None
        self.action = Mock()
        self.action.send_goal_async.return_value = Deferred()
        self.explore_clients = {key: Mock() for key in ('start', 'stop', 'save_map')}
        for client in self.explore_clients.values():
            client.service_is_ready.return_value = True
        self.initialpose = Mock()
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.camera_change = Mock()

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))

    def create_publisher(self, message_type, topic, qos):
        assert message_type is PoseWithCovarianceStamped and topic == '/initialpose'
        return SimpleNamespace(publish=self.initialpose)


def app_bridge(mode, directory):
    bridge = Bridge(None, mode, directory)
    bridge.ros = Harness(bridge)
    return bridge


def telemetry(ws):
    return ws.receive_json()


def command(ws, kind, **payload):
    ws.send_json({'type': kind, **payload})
    return telemetry(ws)


def rejected(ws, kind, **payload):
    ws.send_json({'type': kind, **payload})
    assert 'error' in ws.receive_json()
    return telemetry(ws)


def test_map_frame_and_revision(tmp_path):
    bridge = app_bridge('localization', tmp_path)
    msg, pixels = grid()
    with patch.object(cv2, 'imencode', wraps=cv2.imencode) as encode:
        bridge.map(msg)
        bridge.map(msg)
        assert encode.call_count == 1
    frame = bridge.map_frame
    assert struct.unpack_from('<BIIIffff', frame) == pytest.approx(
        (1, 1, 200, 160, .05, -3, 2, .8))
    decoded = cv2.imdecode(np.frombuffer(frame, np.uint8, offset=29), 0)
    np.testing.assert_array_equal(decoded, np.where(pixels < 0, 127,
                                                    np.rint((100-pixels)*2.54)))
    assert len(frame) < .1*len(json.dumps(pixels.ravel().tolist()))
    static = tmp_path/'dist'
    (static/'assets').mkdir(parents=True)
    (static/'index.html').write_text('<script src="/assets/app.js"></script>')
    (static/'assets/app.js').write_text('ready')
    (tmp_path/'lab.yaml').touch()
    (tmp_path/'lab.pgm').touch()
    (tmp_path/'incomplete.yaml').touch()
    with TestClient(create_app(bridge, static)) as client:
        assert client.get('/api/health').json()['map_rev'] == 1
        assert client.get('/api/maps').json() == {'maps': ['lab']}
        assert 'assets/app.js' in client.get('/').text
        assert client.get('/assets/app.js').text == 'ready'
        with client.websocket_connect('/ws') as ws:
            assert ws.receive_bytes() == frame
            assert telemetry(ws)['map_rev'] == 1
            msg.info.origin.position.y = 3.
            bridge.map(msg)
            assert ws.receive_bytes() == bridge.map_frame
            assert telemetry(ws)['map_rev'] == 2


def test_camera_is_lazy_and_rate_limited(tmp_path):
    bridge = app_bridge('mapping', tmp_path)
    image = Image(width=16, height=8, step=48, encoding='rgb8',
                  data=bytes([255, 0, 0])*128)
    with patch.object(cv2, 'imencode', wraps=cv2.imencode) as encode:
        bridge.camera(image)
        encode.assert_not_called()
        with TestClient(create_app(bridge, tmp_path/'dist')) as client:
            with client.websocket_connect('/ws') as ws:
                telemetry(ws)
                ws.send_json({'type': 'camera', 'enabled': True})
                assert telemetry(ws)['mode'] == 'mapping'
                assert bridge.camera_clients == 1
                bridge.camera(image)
                bridge.camera(image)
                assert telemetry(ws)['mode'] == 'mapping'
                frame = ws.receive_bytes()
                assert frame.startswith(b'\x02\xff\xd8')
                assert encode.call_count == 1
                assert cv2.imdecode(np.frombuffer(frame, np.uint8, offset=1), 1)[0, 0, 2] > 250
        assert bridge.camera_clients == 0
        bridge.camera(image)
        assert encode.call_count == 1


def test_compressed_camera_passthrough_skips_raw_reencode(tmp_path):
    bridge = app_bridge('mapping', tmp_path)
    raw = Image(width=16, height=8, step=48, encoding='rgb8', data=bytes([0, 255, 0])*128)
    jpeg_bytes = b'\xff\xd8\xff\xe0\x00\x10JFIF\xff\xd9'
    comp = CompressedImage(format='rgb8; jpeg compressed bgr8', data=jpeg_bytes)
    with patch.object(cv2, 'imencode', wraps=cv2.imencode) as encode:
        with TestClient(create_app(bridge, tmp_path/'dist')) as client:
            with client.websocket_connect('/ws') as ws:
                telemetry(ws)
                ws.send_json({'type': 'camera', 'enabled': True})
                assert telemetry(ws)['mode'] == 'mapping'
                bridge.camera_compressed(comp)
                bridge.last_camera_encode -= .2
                bridge.camera(raw)
                encode.assert_not_called()
                telemetry(ws)
                assert ws.receive_bytes() == b'\x02' + jpeg_bytes


def test_commands_and_stop(tmp_path):
    bridge = app_bridge('localization', tmp_path)
    with TestClient(create_app(bridge, tmp_path/'dist')) as client:
        with client.websocket_connect('/ws') as ws:
            initial = telemetry(ws)
            assert initial['nav']['status'] == 'IDLE'
            assert set(('pose', 'mode', 'map_rev', 'explore', 'plan', 'gaze', 'nav',
                        'estop', 'recorder')) <= initial.keys()
            assert client.get('/api/health').json()['clients'] == 1
            for malformed in ('{', '[]', '{"type":[]}', '{"type":"goal"}',
                              '{"type":"teleop","vx":NaN,"wz":0}',
                              '{"type":"estop","engaged":"true"}'):
                ws.send_text(malformed)
                assert 'error' in ws.receive_json()
                telemetry(ws)

            command(ws, 'teleop', vx=2, wz=-4)
            twist = bridge.ros.teleop_pub.publish.call_args.args[0]
            assert isinstance(twist, Twist)
            assert (twist.linear.x, twist.angular.z) == (.65, -1.50)
            command(ws, 'teleop', vx=-2, wz=4)
            twist = bridge.ros.teleop_pub.publish.call_args.args[0]
            assert (twist.linear.x, twist.angular.z) == (-.65, 1.50)
            pose = command(ws, 'initialpose', x=1, y=2, yaw=.3)
            assert pose['mode'] == 'localization'
            published = bridge.ros.initialpose.call_args.args[0]
            assert published.pose.pose.position.x == 1
            assert published.pose.pose.position.y == 2
            command(ws, 'goal', x=2, y=3, yaw=0)
            goal = bridge.ros.action.send_goal_async.call_args.args[0]
            assert (goal.pose.pose.position.x, goal.pose.pose.position.y) == (2, 3)
            assert bridge.telemetry['nav']['status'] == 'NAVIGATING'
            bridge.ros.goal_handle = Mock()
            command(ws, 'cancel')
            bridge.ros.goal_handle.cancel_goal_async.assert_called_once()

            bridge.mode = 'mapping'
            command(ws, 'explore', action='start')
            bridge.ros.explore_clients['start'].call_async.assert_called_once_with(Trigger.Request())
            command(ws, 'explore', action='save')
            bridge.ros.explore_clients['save_map'].call_async.assert_called_once_with(Trigger.Request())
            bridge.explore = {'state': 'EXPLORING'}
            assert command(ws, 'estop', engaged=True)['estop']
            bridge.ros.explore_clients['stop'].call_async.assert_called_once()
            assert bridge.estop
            assert bridge.ros.goal_handle.cancel_goal_async.call_count == 2
            rejected(ws, 'teleop', vx=0, wz=.1)
            rejected(ws, 'goal', x=1, y=1, yaw=1)
            bridge.mode = 'localization'
            rejected(ws, 'explore', action='start')
            assert not command(ws, 'estop', engaged=False)['estop']
            command(ws, 'snapshot')
            assert list(tmp_path.glob('flight_*.jsonl'))


def test_recorder_window_and_quota(tmp_path):
    recorder = Recorder(max_dir_bytes=130)
    for stamp in (0, 59, 61):
        recorder.add({'n': stamp}, stamp)
    first = recorder.snapshot(tmp_path, now=61)
    assert [json.loads(line)['n'] for line in first.read_text().splitlines()] == [59, 61]
    for _ in range(5):
        latest = recorder.snapshot(tmp_path, now=61)
    assert latest.exists() and not first.exists()
    assert sum(p.stat().st_size for p in tmp_path.glob('flight_*.jsonl')) <= 130
    recorder.add({'big': 'x'*150}, 130)
    with pytest.raises(ValueError):
        recorder.snapshot(tmp_path, now=130)
    assert latest.exists()


def test_stop_during_goal_acceptance(tmp_path):
    bridge = app_bridge('localization', tmp_path)
    ros = bridge.ros
    ros.command('goal', {'x': 1, 'y': 1, 'yaw': 0})
    response = ros.action.send_goal_async.return_value
    ros.command('estop', {'engaged': True})
    handle = Mock(accepted=True)
    response.callback(Mock(result=lambda: handle))
    handle.cancel_goal_async.assert_called_once()
    ros.teleop_pub.publish.assert_called_once()
    assert ros.teleop_pub.publish.call_args.args[0] == Twist()


def test_only_subscribed_camera_client_receives_frames(tmp_path):
    b = app_bridge('mapping', tmp_path)
    with TestClient(create_app(b, tmp_path)) as client:
        with client.websocket_connect('/ws') as viewer, client.websocket_connect('/ws') as observer:
            telemetry(viewer)
            telemetry(observer)
            command(viewer, 'camera', enabled=True)
            b.camera_frame = b'\x02jpeg'
            b.camera_stamp = 1.
            telemetry(viewer)
            assert viewer.receive_bytes() == b.camera_frame
            for _ in range(3):
                assert telemetry(observer)['mode'] == 'mapping'


def test_estop_sends_zero_before_engaging_mux_lock(tmp_path):
    bridge = app_bridge('mapping', tmp_path)
    ros = bridge.ros
    calls = Mock()
    calls.attach_mock(ros.teleop_pub.publish, 'zero')
    calls.attach_mock(ros.estop_pub.publish, 'lock')
    ros.command('estop', {'engaged': True})
    assert [call[0] for call in calls.method_calls] == ['zero', 'lock']
    assert calls.zero.call_args.args[0] == Twist()
    assert calls.lock.call_args.args[0].data is True


def test_goal_success_publishes_fresh_tf_and_records_completion(tmp_path):
    bridge = app_bridge('localization', tmp_path)
    ros = bridge.ros
    ros.tf = Mock()
    rotation = SimpleNamespace(x=0., y=0., z=0.5, w=math.sqrt(.75))
    ros.tf.lookup_transform.return_value.transform = SimpleNamespace(
        translation=SimpleNamespace(x=1.25, y=-.75), rotation=rotation)
    ros.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=5_500_000_000))
    bridge.telemetry['nav'] = {'status': 'NAVIGATING', 'goal': [1., -1., 0.]}
    ros.on_goal_result(SimpleNamespace(result=lambda: SimpleNamespace(status=4)))
    assert bridge.telemetry['nav']['status'] == 'SUCCEEDED'
    assert bridge.telemetry['nav']['result_pose'] == pytest.approx([1.25, -.75, math.pi/3])
    assert bridge.telemetry['nav']['result_time'] == pytest.approx(5.5)
    _, sample = bridge.recorder.samples[-1]
    assert sample['event'] == 'goal_complete'
    assert sample['nav']['result_pose'] == pytest.approx([1.25, -.75, math.pi/3])


def test_standalone_does_not_own_stack(tmp_path):
    bridge = app_bridge('localization', tmp_path)
    with TestClient(create_app(bridge, tmp_path)) as client:
        health = client.get('/api/health').json()
        assert not health['can_switch_mode'] and health['active_map'] is None
        assert client.post('/api/mode', json={'mode': 'mapping'}).status_code == 409
        with client.websocket_connect('/ws') as ws:
            assert not telemetry(ws)['can_switch_mode']
            assert rejected(ws, 'switch_mode', mode='mapping')['mode'] == 'localization'


def test_managed_modes_and_process_groups(tmp_path):
    runner = tmp_path / 'dummy stack.py'
    runner.write_text("""
import os, signal, sys
from pathlib import Path
def stop(*_):
    Path(prefix + '.stopped').write_text(mode)
    sys.exit(0)
mode, prefix = sys.argv[1:]
signal.signal(signal.SIGINT, stop)
Path(prefix + '.ready').write_text(mode)
signal.pause()
""")

    def wait_ready(name, mode):
        marker = tmp_path / (name + '.ready')
        deadline = time.monotonic() + 3
        while not marker.exists() or marker.read_text() != mode:
            assert time.monotonic() < deadline
            time.sleep(.01)
        marker.unlink()
        proc = bridge.stack
        assert os.getpgid(proc.pid) == proc.pid
        return proc

    bridge = Bridge(None, 'mapping', tmp_path, stack_cmd=shlex.join([sys.executable, str(runner)]))
    bridge.ros = Harness(bridge)
    bridge.ros.tf = Mock()
    with TestClient(create_app(bridge, tmp_path)) as client:
        first = wait_ready('lab_map', 'mapping')
        assert client.get('/api/health').json()['can_switch_mode']
        (tmp_path/'lab.yaml').touch()
        for name in (None, '', '../lab', '/tmp/lab', r'..\lab', 'lab;echo', 'missing', 'lab'):
            reply = client.post('/api/mode', json={'mode': 'localization', 'map_name': name})
            assert reply.status_code == 400
        assert client.post('/api/mode', json={'mode': 'other'}).status_code == 400
        (tmp_path/'lab.pgm').touch()
        switch = {'mode': 'localization', 'map_name': 'lab'}
        bridge.estop = True
        assert client.post('/api/mode', json=switch).status_code == 409
        bridge.estop = False
        assert first.poll() is None
        bridge.explore = {'state': 'COMPLETED'}
        bridge.plan = [[1, 2]]
        bridge.map(grid()[0])
        revision = bridge.map_rev
        assert client.post('/api/mode', json=switch).status_code == 200
        second = wait_ready('lab', 'localization')
        assert first.poll() == 0 and (tmp_path/'lab_map.stopped').read_text() == 'mapping'
        assert not bridge.map_frame and not bridge.explore and not bridge.plan
        bridge.map(grid()[0])
        assert bridge.map_rev > revision
        assert client.get('/api/health').json()['active_map'] == 'lab'
        with client.websocket_connect('/ws') as ws:
            ws.receive_bytes()
            info = telemetry(ws)
            assert info['mode'] == 'localization' and info['active_map'] == 'lab'
            assert info['can_switch_mode']
            bridge.telemetry['nav'] = {'status': 'NAVIGATING'}
            rejected(ws, 'switch_mode', mode='mapping')
            assert second.poll() is None
            bridge.telemetry['nav'] = {'status': 'IDLE'}
            ws.send_json({'type': 'switch_mode', 'mode': 'mapping'})
            deadline = time.monotonic() + 3
            while (info := telemetry(ws))['mode'] != 'mapping':
                assert time.monotonic() < deadline
            assert info['active_map'] is None
            third = wait_ready('lab_map', 'mapping')
            assert second.poll() == 0 and (tmp_path/'lab.stopped').read_text() == 'localization'
    assert third.poll() == 0
    with pytest.raises(ProcessLookupError):
        os.killpg(third.pid, 0)
