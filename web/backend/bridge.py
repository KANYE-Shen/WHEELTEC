import argparse
import asyncio
from contextlib import asynccontextmanager
import json
import math
import os
from pathlib import Path
import re
import shlex
import signal
import struct
import subprocess
import threading
import time

import cv2
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path as NavPath
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

if __package__:
    from .recorder import Recorder
else:
    from recorder import Recorder


class Bridge:
    def __init__(self, ros, mode, map_dir, stack_cmd=None, active_map=None):
        self.ros = ros
        self.mode = mode
        self.map_dir = Path(map_dir)
        self.stack_cmd = stack_cmd
        self.active_map = active_map
        self.stack = None
        self.stack_lock = threading.Lock()
        self.map_rev = 0
        self.map_frame = b''
        self.map_signature = None
        self.telemetry = {'nav': {'status': 'IDLE'}, 'pose': None}
        self.explore = {}
        self.plan = []
        self.estop = False
        self.camera_clients = 0
        self.camera_frame = b''
        self.camera_stamp = 0.0
        self.last_camera_encode = 0.0
        self.last_compressed_camera = 0.0
        self.clients = set()
        self.recorder = Recorder()
        self.lock = threading.Lock()

    def telemetry_json(self):
        with self.lock:
            nav = self.telemetry.get('nav', {'status': 'IDLE'})
            data = {'pose': self.telemetry.get('pose'),
                    'nav': nav.copy() if isinstance(nav, dict) else nav,
                    'sim_time': self.telemetry.get('sim_time'),
                    'mode': self.mode, 'map_rev': self.map_rev,
                    'can_switch_mode': self.stack_cmd is not None,
                    'active_map': self.active_map,
                    'explore': self.explore, 'plan': self.plan,
                    'gaze': self.telemetry.get('gaze'), 'estop': self.estop,
                    'recorder': {'seconds': 60, 'samples': len(self.recorder.samples)}}
        return json.dumps(data, separators=(',', ':'))

    def _validate_map_name(self, map_name):
        if not isinstance(map_name, str) or not re.fullmatch(r'[A-Za-z0-9_-]+', map_name):
            raise ValueError('invalid map_name')
        prefix = self.map_dir / map_name
        if not (prefix.with_suffix('.yaml').is_file() and prefix.with_suffix('.pgm').is_file()):
            raise ValueError(f'map not found: {map_name}')
        return prefix

    def start_stack(self):
        if not self.stack_cmd:
            return
        with self.stack_lock:
            if self.stack is not None and self.stack.poll() is None:
                return
            base = list(self.stack_cmd) if isinstance(self.stack_cmd, (list, tuple)) else shlex.split(
                self.stack_cmd, posix=(os.name != 'nt'))
            prefix = str(self.map_dir / (self.active_map if self.mode == 'localization' and self.active_map else 'lab_map'))
            cmd = base + [self.mode, prefix]
            kwargs = {'start_new_session': True} if os.name == 'posix' else {}
            self.stack = subprocess.Popen(cmd, **kwargs)

    def stop_stack(self):
        with self.stack_lock:
            proc = self.stack
            self.stack = None
        if proc is None or proc.poll() is not None:
            return
        if os.name == 'posix':
            for sig, timeout in ((signal.SIGINT, 5.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
                try:
                    os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    proc.wait(timeout=timeout)
                    break
                except subprocess.TimeoutExpired:
                    continue
        else:
            proc.terminate()
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2.0)

    def switch_mode(self, mode, map_name=None):
        if not self.stack_cmd:
            raise RuntimeError('mode switching is not enabled')
        if mode not in ('mapping', 'localization'):
            raise ValueError('mode must be mapping or localization')
        if mode == 'localization':
            self._validate_map_name(map_name)
        else:
            map_name = None
        if self.estop:
            raise RuntimeError('release E-Stop before switching mode')
        if self.telemetry.get('nav', {}).get('status') == 'NAVIGATING':
            raise RuntimeError('cancel active navigation goal before switching mode')
        self.stop_stack()
        with self.lock:
            self.mode = mode
            self.active_map = map_name
            self.map_signature = None
            self.map_frame = b''
            self.plan = []
            self.explore = {}
            self.telemetry['nav'] = {'status': 'IDLE'}
        self.start_stack()
        return {'ok': True, 'mode': self.mode, 'active_map': self.active_map}

    def map(self, msg):
        data = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        origin = msg.info.origin
        q = origin.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        metadata = (msg.info.width, msg.info.height, msg.info.resolution,
                    origin.position.x, origin.position.y, q.x, q.y, q.z, q.w)
        signature = metadata + (data.tobytes(),)
        with self.lock:
            if signature == self.map_signature:
                return
            image = np.where(data < 0, 127, np.rint((100-data)*2.54)).astype(np.uint8)
            ok, png = cv2.imencode('.png', image)
            if not ok:
                return
            self.map_rev += 1
            self.map_signature = signature
            self.map_frame = struct.pack('<BIIIffff', 1, self.map_rev, msg.info.width,
                msg.info.height, msg.info.resolution, origin.position.x, origin.position.y,
                yaw) + png.tobytes()

    def camera_compressed(self, msg):
        now = time.monotonic()
        if not self.camera_clients or now-self.last_camera_encode < .1:
            return
        payload = bytes(msg.data)
        if not payload.startswith(b'\xff\xd8'):
            return
        with self.lock:
            self.camera_frame = b'\x02' + payload
            self.camera_stamp = now
            self.last_camera_encode = now
            self.last_compressed_camera = now

    def camera(self, msg):
        now = time.monotonic()
        if (not self.camera_clients or now-self.last_camera_encode < .1
                or now-self.last_compressed_camera < 1.0):
            return
        channels = 3
        raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width*channels]
        raw = raw.reshape(msg.height, msg.width, channels)
        if msg.encoding.lower() == 'rgb8':
            raw = cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
        elif msg.encoding.lower() != 'bgr8':
            return
        ok, jpeg = cv2.imencode('.jpg', raw, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.lock:
                self.camera_frame = b'\x02' + jpeg.tobytes()
                self.camera_stamp = now
                self.last_camera_encode = now


class RosBridge(Node):
    def __init__(self, bridge):
        super().__init__('wheeltec_web_bridge')
        self.bridge = bridge
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self, spin_thread=False)
        self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.goal_handle = None
        self.cancel_requested = False
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.teleop_pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.estop_pub = self.create_publisher(Bool, '/e_stop',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', bridge.map, map_qos)
        self.create_subscription(String, '/explore/status', self.on_explore, 10)
        self.create_subscription(NavPath, '/plan', self.on_plan, 5)
        self.camera_subs = []
        self.camera_change = self.create_guard_condition(self.update_camera)
        self.explore_clients = {name: self.create_client(Trigger, '/explore/'+name)
                                for name in ('start', 'stop', 'save_map')}
        self.create_timer(.1, self.tick)

    def update_camera(self):
        if self.bridge.camera_clients and not self.camera_subs:
            self.camera_subs = [
                self.create_subscription(CompressedImage, '/camera/color/image_raw/compressed',
                                         self.bridge.camera_compressed, 10),
                self.create_subscription(Image, '/camera/color/image_raw',
                                         self.bridge.camera, qos_profile_sensor_data),
            ]
        elif not self.bridge.camera_clients and self.camera_subs:
            for sub in self.camera_subs:
                self.destroy_subscription(sub)
            self.camera_subs = []

    def on_explore(self, msg):
        try:
            self.bridge.explore = json.loads(msg.data)
        except json.JSONDecodeError:
            self.bridge.explore = {'state': msg.data}

    def on_plan(self, msg):
        poses = msg.poses
        if len(poses) > 200:
            poses = poses[::math.ceil(len(poses)/200)]
        self.bridge.plan = [[p.pose.position.x, p.pose.position.y] for p in poses]

    def tick(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
            p, q = t.translation, t.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            pose = [p.x, p.y, yaw]
        except Exception:
            pose = None
        self.bridge.telemetry['pose'] = pose
        self.bridge.telemetry['gaze'] = [*pose, 1.0193, 2.4] if pose else None
        self.bridge.telemetry['sim_time'] = self.get_clock().now().nanoseconds / 1e9
        self.bridge.recorder.add({'pose': pose, 'nav': self.bridge.telemetry['nav'].copy(),
                                  'map_rev': self.bridge.map_rev,
                                  'estop': self.bridge.estop})

    @staticmethod
    def number(data, key):
        value = float(data[key])
        if not math.isfinite(value):
            raise ValueError(f'{key} must be finite')
        return value

    def command(self, kind, data):
        b = self.bridge
        if kind == 'goal':
            if b.estop:
                raise ValueError('E-Stop is engaged')
            x, y, yaw = (self.number(data, k) for k in ('x', 'y', 'yaw'))
            if b.mode != 'localization' or b.telemetry['nav']['status'] == 'NAVIGATING':
                raise ValueError('switch to localization and cancel any active goal first')
            if not self.action.server_is_ready():
                raise ValueError('Nav2 is not ready')
            self.cancel_requested = False
            b.plan = []
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.z = math.sin(yaw/2)
            goal.pose.pose.orientation.w = math.cos(yaw/2)
            b.telemetry['nav'] = {'status': 'NAVIGATING', 'goal': [x, y, yaw]}
            self.action.send_goal_async(goal, feedback_callback=self.on_feedback).add_done_callback(
                self.on_goal_response)
        elif kind == 'cancel':
            self.cancel_requested = True
            if self.goal_handle:
                self.goal_handle.cancel_goal_async()
        elif kind == 'initialpose':
            x, y, yaw = (self.number(data, k) for k in ('x', 'y', 'yaw'))
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            msg.pose.pose.orientation.z = math.sin(yaw/2)
            msg.pose.pose.orientation.w = math.cos(yaw/2)
            msg.pose.covariance[0] = msg.pose.covariance[7] = .25
            msg.pose.covariance[35] = .0685
            self.initialpose_pub.publish(msg)
        elif kind == 'teleop':
            if b.estop:
                raise ValueError('E-Stop is engaged')
            msg = Twist()
            msg.linear.x = max(-.65, min(.65, self.number(data, 'vx')))
            msg.angular.z = max(-1.50, min(1.50, self.number(data, 'wz')))
            self.teleop_pub.publish(msg)
        elif kind == 'estop':
            engaged = data.get('engaged')
            if not isinstance(engaged, bool):
                raise ValueError('engaged must be boolean')
            b.estop = engaged
            if engaged:
                # A mux lock blocks new commands; it does not brake the last Twist.
                self.teleop_pub.publish(Twist())
            self.estop_pub.publish(Bool(data=engaged))
            if engaged:
                self.command('cancel', {})
                if self.bridge.explore.get('state') not in (None, 'IDLE', 'COMPLETED', 'STOPPED'):
                    self.explore_clients['stop'].call_async(Trigger.Request())
        elif kind == 'explore':
            action = data.get('action')
            if action == 'save':
                action = 'save_map'
            if b.mode != 'mapping' or action not in self.explore_clients:
                raise ValueError('invalid explore action for mode')
            if action == 'start' and b.estop:
                raise ValueError('E-Stop is engaged')
            client = self.explore_clients[action]
            if not client.service_is_ready():
                raise ValueError(f'/explore/{action} is not ready')
            client.call_async(Trigger.Request())
        else:
            raise ValueError('unknown command')

    def on_feedback(self, msg):
        self.bridge.telemetry['nav']['distance_remaining'] = msg.feedback.distance_remaining

    def on_goal_response(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.bridge.telemetry['nav']['status'] = 'FAILED'
                return
            self.goal_handle = handle
            if self.cancel_requested:
                handle.cancel_goal_async()
            handle.get_result_async().add_done_callback(self.on_goal_result)
        except Exception:
            self.bridge.telemetry['nav']['status'] = 'FAILED'

    def on_goal_result(self, future):
        status = future.result().status
        self.bridge.plan = []
        self.bridge.telemetry['nav']['status'] = {4: 'SUCCEEDED', 5: 'CANCELED'}.get(status, 'FAILED')
        if status == 4:
            try:
                transform = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
                p, q = transform.translation, transform.rotation
                pose = [p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
            except Exception:
                pose = None
            stamp = self.get_clock().now().nanoseconds / 1e9
            self.bridge.telemetry['nav']['result_pose'] = pose
            self.bridge.telemetry['nav']['result_time'] = stamp
            self.bridge.recorder.add({'event': 'goal_complete', 'pose': pose,
                                      'nav': self.bridge.telemetry['nav'].copy(),
                                      'map_rev': self.bridge.map_rev,
                                      'estop': self.bridge.estop})
        self.goal_handle = None


def create_app(bridge, static_dir):
    static_dir = Path(static_dir).resolve()

    @asynccontextmanager
    async def lifespan(_app):
        bridge.start_stack()
        try:
            yield
        finally:
            bridge.stop_stack()

    app = FastAPI(lifespan=lifespan)

    @app.get('/api/health')
    def health():
        return {'ok': True, 'mode': bridge.mode, 'map_rev': bridge.map_rev,
                'estop': bridge.estop, 'clients': len(bridge.clients),
                'can_switch_mode': bridge.stack_cmd is not None,
                'active_map': bridge.active_map}

    @app.post('/api/mode')
    def set_mode(data: dict):
        try:
            return bridge.switch_mode(data.get('mode'), data.get('map_name'))
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        except (ValueError, OSError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.get('/api/maps')
    def maps():
        return {'maps': sorted(p.stem for p in bridge.map_dir.glob('*.yaml')
                               if p.with_suffix('.pgm').is_file())}

    @app.websocket('/ws')
    async def websocket(ws: WebSocket):
        await ws.accept()
        bridge.clients.add(ws)
        ws.map_rev = 0
        ws.camera_stamp = bridge.camera_stamp
        ws.camera_enabled = False
        due = 0.0
        receive = asyncio.create_task(ws.receive_text())
        try:
            while True:
                if time.monotonic() >= due:
                    due = time.monotonic()+.1
                    with bridge.lock:
                        rev, frame = bridge.map_rev, bridge.map_frame
                    if frame and ws.map_rev != rev:
                        await ws.send_bytes(frame)
                        ws.map_rev = rev
                    await ws.send_text(bridge.telemetry_json())
                    with bridge.lock:
                        cam_stamp, cam_frame = bridge.camera_stamp, bridge.camera_frame
                    if ws.camera_enabled and cam_stamp > ws.camera_stamp:
                        ws.camera_stamp = cam_stamp
                        await ws.send_bytes(cam_frame)
                done, _ = await asyncio.wait({receive}, timeout=max(0, due-time.monotonic()))
                if done:
                    try:
                        data = json.loads(receive.result())
                        if not isinstance(data, dict) or not isinstance(data.get('type'), str):
                            raise ValueError('invalid command')
                        kind = data['type']
                        if kind == 'camera':
                            enabled = data.get('enabled')
                            if not isinstance(enabled, bool):
                                raise ValueError('enabled must be boolean')
                            if enabled != ws.camera_enabled:
                                bridge.camera_clients += 1 if enabled else -1
                                ws.camera_enabled = enabled
                                ws.camera_stamp = bridge.camera_stamp
                                bridge.ros.camera_change.trigger()
                        elif kind == 'snapshot':
                            path = bridge.recorder.snapshot(bridge.map_dir)
                            await ws.send_json({'snapshot': path.name})
                        elif kind == 'switch_mode':
                            await asyncio.to_thread(
                                bridge.switch_mode, data.get('mode'), data.get('map_name'))
                        else:
                            bridge.ros.command(kind, data)
                    except (ValueError, RuntimeError, KeyError, TypeError, OverflowError, OSError) as exc:
                        await ws.send_text(json.dumps({'error': str(exc)}))
                    except WebSocketDisconnect:
                        break
                    receive = asyncio.create_task(ws.receive_text())

        except WebSocketDisconnect:
            pass
        finally:
            receive.cancel()
            bridge.clients.discard(ws)
            if ws.camera_enabled:
                bridge.camera_clients -= 1
                bridge.ros.camera_change.trigger()

    if static_dir.is_dir():
        if (static_dir/'assets').is_dir():
            app.mount('/assets', StaticFiles(directory=static_dir/'assets'), name='assets')
        @app.get('/')
        def index():
            return FileResponse(static_dir/'index.html')
    return app


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--mode', choices=('mapping', 'localization'), default='mapping')
    parser.add_argument('--map-dir', default='/tmp')
    parser.add_argument('--static-dir', default='../frontend/dist')
    parser.add_argument('--use-sim-time', action='store_true')
    parser.add_argument('--stack-cmd', default=None)
    parser.add_argument('--active-map', default=None)
    args = parser.parse_args()
    static_dir = Path(args.static_dir)
    if not static_dir.is_absolute():
        static_dir = Path(__file__).parent / static_dir

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:='+str(args.use_sim_time).lower()],
               signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    bridge = Bridge(None, args.mode, args.map_dir, stack_cmd=args.stack_cmd, active_map=args.active_map)
    ros = RosBridge(bridge)
    bridge.ros = ros
    executor = SingleThreadedExecutor()
    executor.add_node(ros)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        import uvicorn
        uvicorn.run(create_app(bridge, static_dir), host=args.host, port=args.port)
    finally:
        bridge.stop_stack()
        executor.shutdown()
        thread.join()
        ros.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
