from array import array
from concurrent.futures import Future
import json
import math
import os
import shlex
import signal
import struct
import subprocess
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
from builtin_interfaces.msg import Time
from fastapi.testclient import TestClient
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path as NavPath
import numpy as np
import pytest
from rcl_interfaces.msg import Log
from sensor_msgs.msg import CompressedImage, Image, Imu, LaserScan
from std_msgs.msg import Float32, Float64, String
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
        self.tf = Mock()
        self.action = Mock()
        self.action.send_goal_async.return_value = Deferred()
        self.explore_clients = {key: Mock() for key in ('start', 'stop', 'save_map', 'reset_map')}
        for client in self.explore_clients.values():
            client.service_is_ready.return_value = True
            client.call_async.return_value = Future()
            client.call_async.return_value.set_result(Trigger.Response(success=True))
        self.initialpose = Mock()
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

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
    rotation = SimpleNamespace(x=0., y=0., z=0.5, w=math.sqrt(.75))
    ros.tf.lookup_transform.return_value.transform = SimpleNamespace(
        translation=SimpleNamespace(x=1.25, y=-.75), rotation=rotation)
    ros.tf.lookup_transform.return_value.header.stamp = Time(sec=5, nanosec=400000000)
    ros.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=5_500_000_000))
    bridge.telemetry['nav'] = {'status': 'NAVIGATING', 'goal': [1., -1., 0.]}
    ros.on_goal_result(SimpleNamespace(result=lambda: SimpleNamespace(status=4)))
    assert bridge.telemetry['nav']['status'] == 'SUCCEEDED'
    assert bridge.telemetry['nav']['result_pose'] == pytest.approx([1.25, -.75, math.pi/3])
    assert bridge.telemetry['nav']['result_time'] == pytest.approx(5.5)
    _, sample = bridge.recorder.samples[-1]
    assert sample['event'] == 'goal_complete'
    assert sample['nav']['result_pose'] == pytest.approx([1.25, -.75, math.pi/3])


def test_preflight_expires_a_cached_transform_in_ros_time(tmp_path):
    bridge = app_bridge('mapping', tmp_path)
    ros = bridge.ros
    transform = TransformStamped()
    transform.header.stamp = Time(sec=9, nanosec=100000000)
    ros.tf.lookup_transform.return_value = transform
    ros.get_clock = lambda: Mock(now=lambda: Mock(nanoseconds=10_000_000_000))
    RosBridge.tick(ros)
    assert bridge.preflight_report()['checks']['tf']['ok']
    for stale in (Time(sec=8), Time(sec=12)):
        transform.header.stamp = stale
        RosBridge.tick(ros)
        assert not bridge.preflight_report()['checks']['tf']['ok']
        assert bridge.telemetry['pose'] is None


def test_corrupt_color_input_does_not_report_camera_ready(tmp_path):
    bridge = app_bridge('mapping', tmp_path)
    bridge.camera_compressed(CompressedImage(data=b'not jpeg'))
    assert not bridge.preflight_report()['checks']['camera']['ok']
    bridge.camera_compressed(CompressedImage(data=b'\xff\xd8'))
    assert not bridge.preflight_report()['checks']['camera']['ok']
    bridge.camera(Image(width=2, height=1, step=6, encoding='rgb8', data=b''))
    assert not bridge.preflight_report()['checks']['camera']['ok']


def test_empty_scan_cannot_keep_lidar_online(tmp_path):
    bridge = app_bridge('mapping', tmp_path)
    bridge.scan(LaserScan())
    assert not bridge.preflight_report()['checks']['lidar']['ok']


def test_slam_localization_needs_the_whole_save_before_stopping_mapping(tmp_path):
    b = Bridge(None, 'mapping', tmp_path, stack_cmd='dummy', require_posegraph=True)
    b.ros = Harness(b)
    with (patch.object(b, 'stop_stack') as stop, patch.object(b, 'start_stack') as start,
          TestClient(create_app(b, tmp_path)) as client):
        for suffix in ('yaml', 'pgm', 'posegraph', 'data'):
            path = tmp_path/('lab.' + suffix)
            path.touch()
            assert client.get('/api/maps').json() == {'maps': []}
            with pytest.raises(ValueError, match='lab'):
                b.switch_mode('localization', 'lab')
            path.write_bytes(b'saved')
        assert client.get('/api/maps').json() == {'maps': ['lab']}
        for state in ('EXPLORING', 'SAVING', 'RECOVERING'):
            b.explore = {'state': state}
            with pytest.raises(RuntimeError):
                b.switch_mode('localization', 'lab')
        stop.assert_not_called()
        assert b.mode == 'mapping'
        b.explore = {'state': 'COMPLETED'}
        assert b.switch_mode('localization', 'lab')['ok']
        stop.assert_called_once()
        assert start.call_count == 2  # lifespan start + mode switch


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
        assert client.post('/api/self_heal').json() == {'ok': True}
        fourth = wait_ready('lab_map', 'mapping')
        assert third.poll() == 0 and fourth.pid != third.pid
    assert fourth.poll() == 0
    for proc in (third, fourth):
        with pytest.raises(ProcessLookupError):
            os.killpg(proc.pid, 0)


def test_logs_deduplicate_and_bound_history(tmp_path):
    b = Bridge(None, 'mapping', tmp_path)
    with patch('time.time', side_effect=[100., 102.49, 102.51]):
        b.add_log('info', '探索', '环视')
        b.add_log('warn', '探索', '环视')
        b.add_log('info', '探索', '环视')
    assert [entry['ts'] for entry in b.logs] == [100., 102.51]
    assert set(b.logs[0]) == {'id', 'ts', 'time', 'level', 'tag', 'msg'}
    for i in range(80):
        b.add_log('info', '系统', str(i))
    assert len(b.logs) == 80
    data = json.loads(b.telemetry_json())
    assert [entry['id'] for entry in data['logs']] == list(range(43, 83))
    assert data['diagnostics'] == {
        'min_scan_m': None, 'front_clear_m': None, 'rear_clear_m': None,
        'persons': 0, 'nearest_person_m': None, 'battery_v': None,
        'cmd_vx': None, 'cmd_wz': None, 'blocked_reason': '',
        'surface_status': 'floor_ok', 'surface_warning': ''}


def test_clear_logs_over_websocket(tmp_path):
    b = Bridge(None, 'mapping', tmp_path)
    b.add_log('warn', '安全', '测试')
    with TestClient(create_app(b, tmp_path)) as client, client.websocket_connect('/ws') as ws:
        assert ws.receive_json()['logs'][0]['msg'] == '测试'
        ws.send_json({'type': 'clear_logs'})
        assert ws.receive_json()['logs'] == []
        b.add_log('warn', '安全', '测试')
        assert ws.receive_json()['logs'][0]['id'] == 2


def test_explore_and_filtered_rosout(tmp_path):
    b = Bridge(None, 'mapping', tmp_path)
    node = SimpleNamespace(bridge=b)
    RosBridge.on_event(node, String(data='开始探索'))
    RosBridge.on_event(node, String(data='{"tag":"导航","level":"info","msg":"前往未知边界探索"}'))
    status = {'state': 'EXPLORING', 'reason': 'FRONTIER', 'recovery_level': 0}
    RosBridge.on_explore(node, String(data=json.dumps(status)))
    assert len(b.logs) == 2
    status.update(reason='planner rejected, waiting for clearance', recovery_level=1)
    with patch.object(b, 'failure') as failure:
        RosBridge.on_explore(node, String(data=json.dumps(status)))
        RosBridge.on_explore(node, String(data=json.dumps(dict(status, plan_ms=55))))
        failure.assert_called_once_with(status['reason'])
    assert len(b.logs) == 3 and '脱困' in b.logs[-1]['msg']
    assert '膨胀' not in b.logs[-1]['msg']
    assert b.explore['plan_ms'] == 55
    RosBridge.on_rosout(node, Log(name='other', level=40, msg='Goal failed'))
    RosBridge.on_rosout(node, Log(name='planner_server', level=20, msg='Goal failed'))
    RosBridge.on_rosout(node, Log(name='planner_server', level=30, msg='unrelated'))
    RosBridge.on_rosout(node, Log(name='collision_monitor', level=20, msg='Creating StopZone'))
    assert len(b.logs) == 3
    RosBridge.on_rosout(node, Log(name='planner_server', level=40, msg='Starting point in lethal space'))
    assert '起点' in b.logs[-1]['msg'] and '不可通行' in b.logs[-1]['msg']
    for name, message, action in [
            ('controller_server', 'RegulatedPurePursuitController detected collision ahead!', '路径跟踪'),
            ('behavior_server', 'Collision Ahead - Exiting Spin', '原地转向')]:
        RosBridge.on_rosout(node, Log(name=name, level=40, msg=message))
        assert action in b.logs[-1]['msg'] and '预测' in b.logs[-1]['msg']
    assert [r['event'] for _, r in b.recorder.samples] == ['collision_prediction'] * 2
    RosBridge.on_rosout(node, Log(name='collision_monitor', level=30, msg='SlowdownZone'))
    assert b.logs[-1]['level'] == 'info' and b.logs[-1]['tag'] == '安全'


def path_at(sec):
    path = NavPath(poses=[PoseStamped(), PoseStamped()])
    path.header.stamp.sec = sec
    path.poses[1].pose.position.x = .2
    return path


def test_explore_plan_belongs_to_current_action_not_last_target(tmp_path):
    b = app_bridge('mapping', tmp_path)
    target = [.2, 0., 0.]

    def report(start):
        data = dict(state='EXPLORING', reason='FRONTIER', target=target, nav_started=start)
        RosBridge.on_explore(b.ros, String(data=json.dumps(data)))
        return json.loads(b.telemetry_json())['plan']

    # The first (possibly only) short plan may beat the status on a different topic.
    RosBridge.on_plan(b.ros, path_at(10))
    assert report(10.) == report(10.) == [[0., 0.], [.2, 0.]]
    b.record(None)
    assert not report(None)  # Cancel pending; the explorer still holds its target.
    assert b.recorder.samples[-1][1]['plan_stamp'] == 10.
    assert '取消' in json.loads(b.telemetry_json())['diagnostics']['blocked_reason']
    RosBridge.on_plan(b.ros, path_at(11))
    assert not report(None)
    b.record(None)
    assert b.recorder.samples[-1][1]['plan_stamp'] is None
    assert not report(12.)  # Reissuing the same target cannot reuse the old path.
    RosBridge.on_plan(b.ros, path_at(13))
    RosBridge.on_plan(b.ros, path_at(11))
    assert report(12.) == [[0., 0.], [.2, 0.]]


def test_legacy_explore_plan_lifetime_and_localization(tmp_path):
    b = app_bridge('mapping', tmp_path)
    target = [.2, 0., 0.]

    def report(state, reason, point):
        data = dict(state=state, reason=reason, target=point)
        RosBridge.on_explore(b.ros, String(data=json.dumps(data)))

    with patch.object(b, 'failure'):
        for status in [('EXPLORING', 'waiting for clearance', None), ('EXPLORING', 'observing', None),
                       ('ALIGNING', 'face viewpoint', target), ('RECOVERING', 'clear', target),
                       ('EXPLORING', 'action failed, replanning', None), ('STOPPED', 'operator stop', None)]:
            report('EXPLORING', 'FRONTIER', target)
            RosBridge.on_plan(b.ros, path_at(10))
            assert json.loads(b.telemetry_json())['plan']
            report(*status)
            assert not json.loads(b.telemetry_json())['plan']
            RosBridge.on_plan(b.ros, path_at(11))
            assert not json.loads(b.telemetry_json())['plan']
    report('RECOVERING', 'escape step', target)
    assert not json.loads(b.telemetry_json())['plan']
    RosBridge.on_plan(b.ros, path_at(12))
    assert json.loads(b.telemetry_json())['plan']

    b = app_bridge('localization', tmp_path)
    b.ros.command('goal', dict(x=.2, y=0., yaw=0.))
    RosBridge.on_plan(b.ros, path_at(13))
    report('STOPPED', 'operator stop', None)
    assert json.loads(b.telemetry_json())['plan']
    b.ros.on_goal_result(SimpleNamespace(result=lambda: SimpleNamespace(status=5)))
    RosBridge.on_plan(b.ros, path_at(14))
    assert not json.loads(b.telemetry_json())['plan']


def test_localization_hides_late_paths_during_cancel_and_after_resend(tmp_path):
    b = app_bridge('localization', tmp_path)
    b.ros.get_clock = lambda: Mock(now=lambda: Mock(to_msg=lambda: Time(sec=12)))
    b.ros.command('goal', dict(x=.2, y=0., yaw=0.))
    RosBridge.on_plan(b.ros, path_at(11))
    assert not json.loads(b.telemetry_json())['plan']
    RosBridge.on_plan(b.ros, path_at(12))
    assert json.loads(b.telemetry_json())['plan']
    b.ros.command('cancel', {})
    RosBridge.on_plan(b.ros, path_at(13))
    assert not json.loads(b.telemetry_json())['plan']


@pytest.mark.parametrize('error, label', [
    ('RegulatedPurePursuitController detected collision ahead!', '碰撞'),
    ("Unable to transform robot pose into global plan's frame", 'TF'),
])
def test_report_controller_failure_only_for_the_blocked_path(tmp_path, error, label):
    b = app_bridge('localization', tmp_path)
    b.ros.command('goal', dict(x=.2, y=0., yaw=0.))
    RosBridge.on_plan(b.ros, path_at(10))
    RosBridge.on_rosout(b.ros, Log(name='controller_server', level=40, msg=error))
    assert label in json.loads(b.telemetry_json())['diagnostics']['blocked_reason']
    RosBridge.on_plan(b.ros, path_at(12))
    assert label not in json.loads(b.telemetry_json())['diagnostics']['blocked_reason']


@pytest.mark.parametrize('action, label', [('follow_path', '跟踪'), ('compute_path_to_pose', '规划')])
def test_log_delayed_action_reply_as_distinct_from_tf_and_collision(tmp_path, action, label):
    b = app_bridge('mapping', tmp_path)
    error = 'Timed out while waiting for action server to acknowledge goal request for ' + action
    RosBridge.on_rosout(b.ros, Log(name='bt_navigator_navigate_to_pose_rclcpp_node', level=30, msg=error))
    assert label in b.logs[-1]['msg'] and '应答超时' in b.logs[-1]['msg']
    entry = b.recorder.samples[-1][1]
    assert entry['event'] == 'action_ack_timeout' and entry['detail'] == error


def test_plan_without_recent_command_does_not_imply_motion(tmp_path):
    b = app_bridge('mapping', tmp_path)
    b.explore = dict(state='EXPLORING', target=[.2, 0., 0.], reason='FRONTIER', nav_started=9.)
    RosBridge.on_plan(b.ros, path_at(10))
    with patch('time.monotonic', return_value=10.) as clock:
        cmd = Twist()
        cmd.linear.x = .12
        RosBridge.on_cmd_vel(b.ros, cmd)
        assert json.loads(b.telemetry_json())['diagnostics']['cmd_vx'] == .12
        clock.return_value += .51
        diag = json.loads(b.telemetry_json())['diagnostics']
        assert diag['cmd_vx'] is None and diag['cmd_wz'] is None
        assert '速度指令' in diag['blocked_reason']
        b.record(None)
        assert b.recorder.samples[-1][1]['diagnostics'] == diag
        RosBridge.on_cmd_vel(b.ros, Twist())
        diag = json.loads(b.telemetry_json())['diagnostics']
        assert diag['cmd_vx'] == 0. and '为零' in diag['blocked_reason']


def test_live_diagnostics_and_expiry(tmp_path):
    b = Bridge(None, 'mapping', tmp_path)
    node = SimpleNamespace(bridge=b)
    scan = LaserScan(angle_min=0., angle_increment=math.pi / 4, range_min=.05, range_max=5.,
                     ranges=[.19, .12, .01, float('nan'), .678, 6., float('inf'), 0.])
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = .236, -.427
    RosBridge.on_cmd_vel(node, cmd)
    RosBridge.on_voltage(node, Float32(data=12.5))
    with patch('time.monotonic', return_value=10.) as clock:
        b.scan(scan)
        scan.ranges[0] = .8
        b.scan(scan)
        diag = json.loads(b.telemetry_json())['diagnostics']
        assert (diag['min_scan_m'], diag['front_clear_m'], diag['rear_clear_m']) == (.12, .19, .68)
        assert (diag['cmd_vx'], diag['cmd_wz'], diag['battery_v']) == (.24, -.43, 12.5)
        assert '0.19' in diag['blocked_reason'] and '防撞' in diag['blocked_reason']
        assert '介入' not in diag['blocked_reason']
        RosBridge.on_persons(node, String(data='{"boxes":[{"depth_m":1.8},{"depth_m":0.99}]}'))
        diag = json.loads(b.telemetry_json())['diagnostics']
        assert diag['persons'] == 2 and diag['nearest_person_m'] == .99
        assert '行人' in diag['blocked_reason'] and '0.99' in diag['blocked_reason']
        assert '避让' not in diag['blocked_reason']  # Only a distance, not a controller state.
        b.estop = True
        assert json.loads(b.telemetry_json())['diagnostics']['blocked_reason'] == '急停已按下'
        b.estop = False
        clock.return_value = 11.51
        b.scan(scan)
        diag = json.loads(b.telemetry_json())['diagnostics']
        assert diag['persons'] == 0 and diag['nearest_person_m'] is None
        assert '拐角' in diag['blocked_reason'] and '0.12' in diag['blocked_reason']
        clock.return_value = 12.
        scan.ranges = [float('inf')] * 8
        b.scan(scan)
        diag = json.loads(b.telemetry_json())['diagnostics']
        assert diag['min_scan_m'] is None and diag['blocked_reason'] == ''


@pytest.mark.parametrize('transport', ['ws', 'http'])
def test_reset_map(tmp_path, transport):
    b = app_bridge('mapping', tmp_path)
    b.map(grid()[0])
    b.plan, b.dirty_from_carry = [[1., 2.]], True
    b.telemetry['nav']['status'] = 'NAVIGATING'
    b.ros.goal_handle = Mock()
    assert json.loads(b.telemetry_json())['map_ready'] is True
    with TestClient(create_app(b, tmp_path)) as client:
        if transport == 'http':
            assert client.post('/api/reset_map').json() == {'ok': True}
        else:
            with client.websocket_connect('/ws') as ws:
                ws.receive_bytes()
                telemetry(ws)
                assert command(ws, 'reset_map')['plan'] == []
    b.ros.goal_handle.cancel_goal_async.assert_called_once()
    b.ros.teleop_pub.publish.assert_called_with(Twist())
    b.ros.explore_clients['reset_map'].call_async.assert_called_once_with(Trigger.Request())
    assert b.map_signature is None and b.map_frame == b'' and not b.plan
    assert json.loads(b.telemetry_json())['map_ready'] is False
    assert not b.dirty_from_carry and not b.cold_boot_unmapped
    assert b.logs[-1]['level'] == 'recovery' and '原点已归零' in b.logs[-1]['msg']
    b.map(grid()[0])
    assert b.map_rev == 2 and b.map_frame
    assert json.loads(b.telemetry_json())['map_ready'] is True


@pytest.mark.parametrize('ax,az,gy', [(2.8, 9.39, 0.), (0., 12.2, 0.), (0., 9.8, .66)])
def test_sim_carry_rejects_drive_impulses_but_stops_for_handling(tmp_path, ax, az, gy):
    b = Bridge(None, 'mapping', tmp_path, use_sim_time=True)
    b.ros = Harness(b)
    b.explore = {'state': 'EXPLORING'}
    stop = b.ros.explore_clients['stop'].call_async
    with patch('time.monotonic', return_value=0.) as clock:
        def sample(x=0., y=0., z=9.8, rate=0.):
            imu = Imu()
            imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = x, y, z
            imu.angular_velocity.y = rate
            b.imu(imu)
            clock.return_value += .02

        for _ in range(5):
            sample()
        # Two successive 50 Hz samples during an ordinary Gazebo acceleration.
        sample(12.303, 2.044, 9.801)
        sample(8.355, -3.507, 9.801)
        for _ in range(5):
            sample()
        stop.assert_not_called()
        assert not b.dirty_from_carry

        for _ in range(5):
            sample(ax, z=az, rate=gy)
        assert b.handling_state == 'airborne'
        stop.assert_called_once_with(Trigger.Request())
        b.ros.teleop_pub.publish.assert_called_once_with(Twist())
        for _ in range(5):
            sample()
        assert b.diagnostics['surface_status'] == 'needs_reset'


@pytest.mark.parametrize('ax,az,gy', [(.3, .95, 0.), (0., 12.2, 0.), (0., 1., .66)])
def test_carry_stops_then_resets_once_on_landing(tmp_path, ax, az, gy):
    b = app_bridge('mapping', tmp_path)
    b.map(grid()[0])
    b.explore = {'state': 'RECOVERING'}
    clients = b.ros.explore_clients
    imu = Imu()
    imu.linear_acceleration.x, imu.linear_acceleration.z = ax, az
    imu.angular_velocity.y = gy
    with patch('time.monotonic', return_value=10.) as clock:
        b.imu(imu)
        clock.return_value += .2
        b.imu(imu)
        assert b.dirty_from_carry and b.handling_state == 'airborne'
        assert b.diagnostics['surface_status'] == 'airborne'
        clients['stop'].call_async.assert_called_once_with(Trigger.Request())
        assert b.logs[-1]['tag'] == '安全'
        imu.linear_acceleration.x, imu.linear_acceleration.z = 0., 9.80665
        imu.angular_velocity.y = 0.
        b.imu(imu)
        assert b.handling_state == 'airborne'  # rate limited
        clock.return_value += .2
        b.imu(imu)
    assert b.diagnostics['surface_status'] == 'needs_reset'
    b.explore = {'state': 'STOPPED'}
    b.ros.command('explore', {'action': 'start'})
    assert not b.dirty_from_carry and b.diagnostics['surface_status'] == 'floor_ok'
    b.map(grid()[0])
    b.ros.command('explore', {'action': 'stop'})
    b.ros.command('explore', {'action': 'start'})
    assert b.map_frame and clients['start'].call_async.call_count == 2
    clients['reset_map'].call_async.assert_called_once()


@pytest.mark.parametrize('az,gy', [(5., 0.), (12.2, 0.), (9.8, .66)])
def test_sim_carry_drive_impulse_cannot_mask_lift_or_rotation(tmp_path, az, gy):
    b = Bridge(None, 'mapping', tmp_path, use_sim_time=True)
    imu = Imu()
    imu.linear_acceleration.x, imu.linear_acceleration.z = 4., az
    imu.angular_velocity.y = gy
    b.imu(imu)
    assert b.handling_state == 'airborne'


def test_desk_edge_warning(tmp_path):
    b = app_bridge('mapping', tmp_path)
    b.floor_drop(Float64(data=.181))
    d = json.loads(b.telemetry_json())['diagnostics']
    assert d['surface_status'] == 'desk_edge' and '落差 >15cm' in d['surface_warning']
    b.floor_drop(Float64(data=.18))
    assert b.diagnostics['surface_status'] == 'floor_ok' and not b.diagnostics['surface_warning']


def test_cold_start_and_first_drive(tmp_path):
    for kind, data in [('explore', {'action': 'start'}), ('teleop', {'vx': .1, 'wz': 0.})]:
        b = app_bridge('mapping', tmp_path)
        reset = b.ros.explore_clients['reset_map'].call_async
        b.ros.command('teleop', {'vx': 0., 'wz': 0.})
        reset.assert_not_called()
        b.ros.command(kind, data)
        b.ros.command(kind, data)
        reset.assert_called_once()
        assert not b.cold_boot_unmapped
        if kind == 'explore':
            assert b.ros.explore_clients['start'].call_async.call_count == 2
        else:
            assert b.ros.teleop_pub.publish.call_args.args[0].linear.x == .1


def test_stop_during_cold_reset_cancels_pending_start(tmp_path):
    b = app_bridge('mapping', tmp_path)
    clients = b.ros.explore_clients

    def stop_before_ack(_):
        b.ros.command('explore', {'action': 'stop'})
        return clients['reset_map'].call_async.return_value

    clients['reset_map'].call_async.side_effect = stop_before_ack
    b.ros.command('explore', {'action': 'start'})
    clients['start'].call_async.assert_not_called()


def test_reset_failure_prevents_start_and_preserves_dirty_map(tmp_path):
    b = app_bridge('mapping', tmp_path)
    b.map(grid()[0])
    b.dirty_from_carry = True
    clients = b.ros.explore_clients
    failed = Future()
    failed.set_result(Trigger.Response(success=False, message='SLAM unavailable'))
    clients['reset_map'].call_async.return_value = failed
    with pytest.raises(RuntimeError, match='SLAM unavailable'):
        b.ros.command('explore', {'action': 'start'})
    clients['start'].call_async.assert_not_called()
    assert b.dirty_from_carry and b.map_frame
    assert json.loads(b.telemetry_json())['map_ready'] is True


def test_command_logs(tmp_path):
    b = app_bridge('mapping', tmp_path)
    b.map(grid()[0])
    for action in ('start', 'stop', 'save'):
        b.ros.command('explore', {'action': action})
    for engaged in (True, False):
        b.ros.command('estop', {'engaged': engaged})
    b.mode = 'localization'
    b.ros.command('goal', {'x': 1., 'y': -2., 'yaw': 0.})
    assert [entry['msg'] for entry in b.logs] == [
        '开始全自动建图', '停止自主建图', '保存地图', '按下紧急停车', '解除紧急停车',
        '发送定点导航目标 (1.00, -2.00)']
    with patch.object(b, 'failure') as failure:
        b.ros.on_goal_response(SimpleNamespace(result=lambda: SimpleNamespace(accepted=False)))
        failure.assert_called_once_with('goal rejected')
        assert b.recorder.samples[-1][1]['nav']['goal'] == [1., -2., 0.]
    assert '拒绝' in b.logs[-1]['msg']


BROWSER_MS = 1767225600123  # 2026-01-01 00:00:00.123 UTC


def test_preflight_freshness_and_critical_checks(tmp_path, monkeypatch):
    b = app_bridge('mapping', tmp_path)
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    with (patch('time.monotonic', return_value=10.) as now,
          patch('shutil.disk_usage', return_value=SimpleNamespace(free=2**30)) as disk):
        initial = json.loads(b.telemetry_json())['preflight']
        assert not initial['ok'] and not initial['checks']['nav2']['ok']
        assert initial['checks']['dds']['ok'] and initial['checks']['battery']['ok']
        b.telemetry['pose'] = [0., 0., 0.]
        b.ros.action.server_is_ready.return_value = True
        RosBridge.check_nav_ready(b.ros)
        scan = LaserScan(ranges=[1.], range_max=5.)
        jpeg = CompressedImage(data=cv2.imencode('.jpg', np.zeros((8, 8), np.uint8))[1].tobytes())
        b.scan(scan)
        b.camera_compressed(jpeg)
        assert not b.camera_frame and b.last_cam_rx == b.last_scan_rx == 10.
        assert json.loads(b.telemetry_json())['preflight'] == initial
        now.return_value = 11.
        report = json.loads(b.telemetry_json())['preflight']
        assert report['ok'] and report['checks']['camera']['ok']
        assert report['ready_label'] == '整备就绪'
        assert b.ros.action.server_is_ready.call_count == 1
        RosBridge.on_voltage(b.ros, Float32(data=10.7))
        report = b.preflight_report()
        assert not report['ok'] and report['checks']['battery']['warn']
        RosBridge.on_voltage(b.ros, Float32(data=10.8))
        now.return_value = 12.5
        assert not b.preflight_report()['checks']['lidar']['ok']
        now.return_value = 13.
        b.scan(scan)
        report = b.preflight_report()
        assert not report['ok'] and not report['checks']['camera']['ok']
        assert report['ready_label'] == '需关注 (1项)'
        monkeypatch.delenv('ROS_LOCALHOST_ONLY')
        with patch('time.time', return_value=946684800.):
            assert b.preflight_report()['ready_label'] == '需关注 (3项)'
        monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
        b.camera_compressed(jpeg)
        assert disk.call_count == 1
        now.return_value = 15.
        disk.return_value.free = 2**30 - 1
        assert not b.preflight_report()['ok'] and disk.call_count == 2


def test_live_clock_and_snapshot(tmp_path):
    b = app_bridge('mapping', tmp_path)
    b.explore = {'state': 'EXPLORING'}
    with TestClient(create_app(b, tmp_path)) as client, client.websocket_connect('/ws') as ws:
        telemetry(ws)
        with (patch('time.time', return_value=946684800.),
              patch('time.gmtime', return_value=time.gmtime(946684800)),
              patch('subprocess.run') as run):
            b.add_log('info', '系统', '启动')
            b.recorder.add({'event': 'boot'}, timestamp=b.wall_time() - 1)
            assert not client.get('/api/preflight').json()['checks']['clock']['ok']
            for invalid in ('bad', 1735689599999, 10**30):
                assert client.post('/api/preflight', json={'client_ms': invalid}).status_code == 400
            report = command(ws, 'sync_clock', client_ms=BROWSER_MS)['preflight']
            assert report['clock_mode'] == 'offset' and report['clock_status'] == 'virtual_synced'
            assert b.wall_time() == pytest.approx(BROWSER_MS / 1000, abs=.001)
            b.add_log('info', '系统', '测试')
            assert b.logs[-1]['time'] == time.strftime('%H:%M:%S', time.localtime(BROWSER_MS / 1000))
            assert b.logs[-1]['ts'] == round(BROWSER_MS / 1000, 2)
            b.ros.tf.lookup_transform.side_effect = LookupError
            b.ros.get_clock = lambda: Mock(now=lambda: Mock(nanoseconds=0))
            RosBridge.tick(b.ros)
            name = command(ws, 'snapshot')['snapshot']
            assert name.startswith('flight_20260101T000000_')
            boot, sample = map(json.loads, (tmp_path/name).read_text().splitlines())
            assert boot['timestamp'] == b.wall_time() - 1 and sample['timestamp'] == b.wall_time()
            assert b.logs[0]['time'] == b.logs[-1]['time']
            b.explore = {}
            assert client.post('/api/preflight', json={'client_ms': BROWSER_MS}).json()['checks']['clock']['ok']
            assert client.post('/api/self_heal', json={}).status_code == 409
            run.assert_not_called()


def test_self_heal_requires_idle_stack(tmp_path):
    b = app_bridge('mapping', tmp_path)
    b.stack_cmd = 'dummy'
    with patch.object(b, 'stop_stack') as stop, patch.object(b, 'start_stack') as start:
        for state in ('STARTUP_SWEEP', 'EXPLORING', 'GAZING', 'ALIGNING', 'RECOVERING', 'RETURNING', 'SAVING'):
            b.explore = {'state': state}
            with pytest.raises(RuntimeError):
                b.self_heal(BROWSER_MS)
        b.explore = {'state': 'STOPPED'}
        b.telemetry['nav']['status'] = 'NAVIGATING'
        with pytest.raises(RuntimeError):
            b.self_heal(BROWSER_MS)
        b.ros.teleop_pub.publish.assert_not_called()
        stop.assert_not_called()
        start.assert_not_called()


@pytest.mark.parametrize('outcome', [0, 1, subprocess.TimeoutExpired('date', 2), FileNotFoundError()])
def test_self_heal_clock_only_between_stop_and_start(tmp_path, outcome):
    b = app_bridge('localization', tmp_path)
    b.stack_cmd, b.active_map = 'dummy', 'lab'
    b.nav_ready = True
    b.telemetry['pose'] = [0., 0., 0.]
    order = Mock()
    order.attach_mock(b.ros.teleop_pub.publish, 'zero')
    utc = time.gmtime
    with (patch('time.time', return_value=946684800.) as clock,
          patch('time.gmtime', side_effect=lambda: utc(clock())),
          patch('subprocess.run') as run):
        b.stop_stack, b.start_stack = order.stop, order.start
        order.attach_mock(run, 'date')

        def set_date(*args, **kwargs):
            if isinstance(outcome, Exception):
                raise outcome
            if not outcome:
                clock.return_value = BROWSER_MS // 1000 + 2
                # A ROS timer may run after date changes the OS clock but before sudo exits.
                assert b.wall_time() == clock.return_value
            return SimpleNamespace(returncode=outcome)

        run.side_effect = set_date
        b.sync_clock(BROWSER_MS)
        clock.return_value += 2
        assert b.self_heal() == {'ok': True}
        assert [call[0] for call in order.method_calls] == ['zero', 'stop', 'date', 'start']
        assert order.zero.call_args.args[0] == Twist()
        run.assert_called_once_with(['sudo', '-n', 'date', '-u', '-s', '@1767225602'], timeout=2, capture_output=True)
        assert b.clock_synced == (outcome == 0)
        assert (b.clock_offset_s == 0.) == (outcome == 0)
        assert b.wall_time() == pytest.approx(1767225602., abs=.2)
        assert b.active_map == 'lab' and b.mode == 'localization'
        assert not b.nav_ready and b.telemetry['pose'] is None
        if not outcome:
            assert b.logs[-1]['msg'] == '已与浏览器静默同步车端系统时钟'
        b.ros.tf.clear.assert_called_once()


def test_self_heal_http_and_ws(tmp_path, monkeypatch):
    b = app_bridge('mapping', tmp_path)
    b.stack_cmd = 'dummy'
    monkeypatch.setenv('EXPLORE_AUTOSTART', 'true')
    with (patch('subprocess.Popen') as launch, patch('subprocess.run') as run,
          patch('time.gmtime', return_value=time.gmtime(BROWSER_MS // 1000)),
          patch.object(b, 'stop_stack'), TestClient(create_app(b, tmp_path)) as client):
        launch.return_value.poll.return_value = 0
        b.explore = {'state': 'EXPLORING'}
        assert client.post('/api/self_heal', json={}).status_code == 409
        b.explore = {'state': 'IDLE'}
        assert client.post('/api/self_heal', json={'client_ms': BROWSER_MS}).json() == {'ok': True}
        with client.websocket_connect('/ws') as ws:
            telemetry(ws)
            assert command(ws, 'self_heal')['mode'] == 'mapping'
        assert launch.call_count == 3
        assert launch.call_args.kwargs['env']['EXPLORE_AUTOSTART'] == 'false'
        assert launch.call_args.kwargs['env']['ROS_LOCALHOST_ONLY'] == '1'
        run.assert_not_called()


def test_lingering_stack_children_keep_virtual_time_and_prevent_overlap(tmp_path):
    b = app_bridge('mapping', tmp_path)
    b.stack_cmd, b.stack = 'dummy', Mock(pid=123)
    b.stack.poll.return_value = 0
    with (patch('time.time', return_value=946684800.),
          patch('time.gmtime', return_value=time.gmtime(946684800)),
          patch('os.killpg') as group, patch('subprocess.run') as run,
          patch.object(b, 'start_stack') as start):
        with pytest.raises(RuntimeError, match='process group'):
            b.self_heal(BROWSER_MS)
        group.assert_called_once_with(123, 0)
        run.assert_not_called()
        start.assert_not_called()
        assert b.preflight_report()['clock_status'] == 'virtual_synced'


def test_mode_switch_stops_for_lingering_group_before_swapping_map(tmp_path):
    b = app_bridge('localization', tmp_path)
    b.stack_cmd, b.active_map = 'dummy', 'lab'
    b.stack = Mock(pid=123)
    b.stack.poll.return_value = 0
    with patch('os.killpg') as group, patch.object(b, 'start_stack') as start:
        with pytest.raises(RuntimeError, match='process group'):
            b.switch_mode('mapping')
        group.assert_called_once_with(123, 0)
        start.assert_not_called()
    assert b.mode == 'localization' and b.active_map == 'lab'


def test_clearance_subscription_and_threshold_change(tmp_path):
    b = app_bridge('mapping', tmp_path)
    msg, pixels = grid()
    b.map(msg)
    b.explore = dict(clearance_m=.22, stop_m=.32)
    with TestClient(create_app(b, tmp_path)) as client, client.websocket_connect('/ws') as ws:
        assert ws.receive_bytes() == b.map_frame
        telemetry(ws)
        ws.send_json({'type': 'clearance', 'enabled': True})
        for clearance, stop in [(.22, .32), (.13, .20)]:
            frame = ws.receive_bytes()
            assert struct.unpack_from('<BIff', frame) == pytest.approx((3, 1, clearance, stop))
            mask = cv2.imdecode(np.frombuffer(frame, np.uint8, offset=13), cv2.IMREAD_UNCHANGED)
            assert not mask[(pixels < 0) | (pixels >= 50), 3].any()
            assert mask[65, 58, 3] == 160 and mask[65, 50, 3] == 0
            assert mask[65, 55, 3] == (105 if clearance == .22 else 0)
            telemetry(ws)
            b.explore = dict(clearance_m=.13, stop_m=.20)
        assert telemetry(ws)['map_rev'] == 1
    np.testing.assert_array_equal(np.asarray(msg.data).reshape(pixels.shape), pixels)


def test_failure_records_tf_goal_and_command(tmp_path):
    b = app_bridge('mapping', tmp_path)
    b.telemetry['pose'] = [1., 2., .3]
    cmd = Twist()
    cmd.linear.x = .12
    RosBridge.on_cmd_vel(b.ros, cmd)
    b.explore = dict(state='EXPLORING', target=[2., 3., 0.], reason='FRONTIER')
    RosBridge.on_rosout(b.ros, Log(name='controller_server', level=40,
                         msg='Exception in transformPose: Lookup would require extrapolation into the future.'))
    status = dict(state='RECOVERING', reason='clear', recovery_level=1)
    RosBridge.on_explore(b.ros, String(data=json.dumps(status)))
    for _ in range(100):
        if any(entry['tag'] == '复盘' for entry in b.logs):
            break
        time.sleep(.01)
    path, = tmp_path.glob('flight_*.jsonl')
    before, after = map(json.loads, path.read_text().splitlines())
    assert before['event'] == 'tf_error' and before['explore']['target'] == [2., 3., 0.]
    assert after['event'] == 'failure' and after['failure'] == 'clear'
    assert after['diagnostics']['cmd_vx'] == .12 and after['pose'] == [1., 2., .3]
    assert after['event_id']


def test_explore_records_new_goal_before_next_periodic_sample(tmp_path):
    b = app_bridge('mapping', tmp_path)
    first, second = [1., 0., 0.], [3., 0., 0.]
    for target in (first, first, second, second):
        status = dict(state='EXPLORING', reason='FRONTIER', target=target)
        RosBridge.on_explore(b.ros, String(data=json.dumps(status)))
    with patch.object(b, 'failure') as failure:
        status.update(reason='planner rejected, waiting for clearance', target=None)
        RosBridge.on_explore(b.ros, String(data=json.dumps(status)))
        failure.assert_called_once_with(status['reason'])
    assert [(s['event'], s['explore']['target']) for _, s in b.recorder.samples] == [
        ('goal_sent', first), ('goal_sent', second)]


def test_failure_edges_not_status_heartbeats(tmp_path):
    b = app_bridge('mapping', tmp_path)
    with patch.object(b, 'failure') as failure:
        for state, reason in [('RECOVERING', 'clear'), ('RECOVERING', 'clear'),
                              ('EXPLORING', 'FRONTIER'), ('RECOVERING', 'clear'),
                              ('RETURNING', 'no viewpoint'), ('SAVING', 'return blocked'),
                              ('COMPLETED', 'return blocked')]:
            RosBridge.on_explore(b.ros, String(data=json.dumps(dict(state=state, reason=reason))))
        for level in [1, 1, 2]:
            RosBridge.on_explore(b.ros, String(data=json.dumps(
                dict(state='RECOVERING', reason='clear', recovery_level=level))))
        assert [c.args[0] for c in failure.call_args_list] == [
            'clear', 'clear', 'no viewpoint', 'return blocked', 'clear', 'clear']


@pytest.mark.parametrize('sim', [True, False])
def test_first_interrupt_allows_sim_launch_to_stop_its_bridge_in_order(tmp_path, sim):
    b = Bridge(None, 'mapping', tmp_path, use_sim_time=sim)
    proc = b.stack = Mock(pid=123)
    proc.poll.side_effect = [None, 0, 0]
    with patch.object(b, '_group_alive', return_value=False), patch('os.killpg') as group:
        b.stop_stack()
    if sim:
        proc.send_signal.assert_called_once_with(signal.SIGINT)
        group.assert_not_called()
    else:
        group.assert_called_once_with(123, signal.SIGINT)
        proc.send_signal.assert_not_called()
