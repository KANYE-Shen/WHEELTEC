import argparse
import asyncio
from collections import deque
from contextlib import asynccontextmanager, contextmanager
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import struct
import subprocess
import threading
import time
from uuid import uuid4

import cv2
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path as NavPath
import numpy as np
from rcl_interfaces.msg import Log
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.logging import LoggingSeverity
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, Imu, LaserScan
from std_msgs.msg import Bool, Float32, Float64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

if __package__:
    from .recorder import Recorder
else:
    from recorder import Recorder


MIN_EPOCH_S = 1735689600  # 2025-01-01 UTC
EXPLORE_REASONS = {
    'waiting for sensors and Nav2': '等待传感器与 Nav2 激活就绪',
    'inspect quadrant': '执行初始 360° 环视建图',
    'FRONTIER': '前往未知边界探索',
    'COVERAGE': '补扫深度相机盲区',
    'GAZE': '转向凝视确认细小障碍',
    'TRANSIT': '绕行动态走廊过渡点',
    'waiting for clearance': '前方空间受限或有行人，等待净空',
    'planner rejected, waiting for clearance': '导航快速中止，暂缓该目标并重新选点',
    'action failed, replanning': '当前路径受阻，重新规划新目标',
    'operator stop': '已手动停止自主建图',
    'inspection complete': '可达区域巡检结束',
    'operator save': '手动保存地图', 'observing': '已到达目标，观察周围环境',
    'face viewpoint': '调整朝向，对准观察点', 'time budget': '探索时间已到',
    'map or pose graph save failed': '地图或位姿图保存失败', 'save timed out': '保存地图超时',
    'invalid goal': '导航目标无效', 'startup spin blocked': '初始环视受阻',
}
EXPLORE_STATES = {
    'IDLE': '等待开始探索', 'STARTUP_SWEEP': '初始环视', 'EXPLORING': '自主探索中',
    'GAZING': '凝视观察', 'ALIGNING': '调整朝向', 'RETURNING': '返回起点',
    'SAVING': '正在保存地图', 'COMPLETED': '建图完成', 'STOPPED': '探索已停止',
}
ACTIVE_EXPLORATION = {'STARTUP_SWEEP', 'EXPLORING', 'GAZING', 'ALIGNING', 'RECOVERING', 'RETURNING'}
SURFACE_WARNINGS = {
    'airborne': '检测到小车被搬动/倾斜',
    'desk_edge': '疑似位于桌面/台阶边缘（前方地面落差 >15cm），请移至平地再启动运动',
    'needs_reset': '小车已被搬动，开始建图时将自动清空旧图',
    'floor_ok': '',
}
ROSOUT_NODES = {'planner_server', 'controller_server', 'bt_navigator', 'collision_monitor',
                'bt_navigator_navigate_to_pose_rclcpp_node',
                'behavior_server', 'explorer_node', 'motion_gated_slam', 'astra_filter', 'map_fuser'}
NAV_WARNINGS = (
    (('extrapolation into the future',), '导航缺少对应时刻的坐标变换（TF），请检查定位更新与传感器时间戳'),
    (('unable to transform robot pose into global plan',), '定位变换（TF）不可用，已中止路径跟踪'),
    (('acknowledge goal request for compute_path_to_pose',), '路径规划请求应答超时'),
    (('acknowledge goal request for follow_path',), '路径跟踪请求应答超时'),
    (('starting point in lethal space',), '规划起点落在不可通行区，请核对定位与代价地图'),
    (('detected collision ahead',), '路径跟踪预测到碰撞，已中止当前跟踪'),
    (('collision ahead - exiting spin',), '原地转向预测到碰撞，已中止旋转'),
    (('failed to create plan', 'failed to generate a valid path'), '路径规划未找到可行路线，切换候选目标'),
    (('failed to make progress',), '小车在当前位置推进受阻，触发进度保护'),
    (('goal failed', 'aborting handle'), '当前子目标执行中断，交由探索器切换策略'),
)


def stamp_seconds(stamp):
    return (stamp.sec * 10**9 + stamp.nanosec) * 1e-9


class Bridge:
    def __init__(self, ros, mode, map_dir, stack_cmd=None, active_map=None, use_sim_time=False,
                 require_posegraph=False):
        self.ros = ros
        self.mode = mode
        self.map_dir = Path(map_dir)
        self.require_posegraph = require_posegraph
        self.use_sim_time = use_sim_time
        self.stack_cmd = stack_cmd
        self.active_map = active_map
        self.stack = None
        self.stack_lock = threading.RLock()
        self.clock_offset_s = 0.0
        self.clock_synced = time.gmtime().tm_year >= 2025
        self.nav_ready = False
        self.last_scan_rx = self.last_cam_rx = self.last_bpu_rx = -math.inf
        self._preflight_at = self._disk_at = -math.inf
        self.map_rev = 0
        self.map_frame = b''
        self.map_signature = None
        self.telemetry = {'nav': {'status': 'IDLE'}, 'pose': None}
        self.explore = {}
        self.plan = []
        self.plan_stamp = None
        self.plan_block_reason = ''
        self.last_cmd_rx = -math.inf
        self.estop = False
        self.logs = deque(maxlen=80)
        self.log_seq = 0
        self.last_event = None
        self.diagnostics = dict(min_scan_m=None, front_clear_m=None, rear_clear_m=None,
                                persons=0, nearest_person_m=None, battery_v=None,
                                cmd_vx=None, cmd_wz=None, blocked_reason='')
        self.last_imu = self.last_lift = -math.inf
        self.sim_tilt = deque(maxlen=5)
        self.stop_seq = 0
        self.handling_state = 'floor_ok'
        self.desk_edge = self.dirty_from_carry = False
        self.cold_boot_unmapped = mode == 'mapping' and not use_sim_time
        self._surface_status()
        self.last_scan = -math.inf
        self.scan_geometry = None
        self.camera_clients = 0
        self.camera_frame = b''
        self.camera_stamp = 0.0
        self.last_camera_encode = 0.0
        self.last_compressed_camera = 0.0
        self.clients = set()
        self.recorder = Recorder()
        self.snapshot_lock = threading.Lock()
        self.lock = threading.Lock()

    def _os_time(self):
        now = time.time()
        # The OS can step before sudo returns; do not apply the cold-boot offset twice.
        if not self.clock_synced and now >= MIN_EPOCH_S:
            self.clock_offset_s = 0.
        self.clock_synced = now >= MIN_EPOCH_S
        return now

    def wall_time(self):
        return self._os_time() + self.clock_offset_s

    def sync_clock(self, client_ms):
        if (not isinstance(client_ms, (int, float)) or
                not MIN_EPOCH_S * 1000 <= client_ms < 253402300800000):
            raise ValueError('invalid client_ms')
        with self.lock:
            offset = client_ms / 1000. - self._os_time()
            new_offset = offset if abs(offset) > 5. else 0.
            delta = new_offset - self.clock_offset_s
            self.clock_offset_s = new_offset
            # Keep the cold-boot history rather than aging it out by decades on first sync.
            if abs(delta) > 5.:
                for entry in self.logs:
                    entry['ts'] = round(entry['ts'] + delta, 2)
                    entry['time'] = time.strftime('%H:%M:%S', time.localtime(entry['ts']))
                self.recorder.samples = deque((t + delta, v) for t, v in self.recorder.samples)
            self._preflight_at = -math.inf

    def record(self, pose, **extra):
        with self.lock:
            self.recorder.add(dict(pose=pose, nav=self.telemetry['nav'].copy(),
                                   plan_stamp=self.plan_stamp if self._active_plan() else None,
                                   explore=self.explore, diagnostics=self._diagnostics_snapshot(),
                                   mode=self.mode, map_rev=self.map_rev, estop=self.estop, **extra),
                              timestamp=self.wall_time())

    def failure(self, reason):
        self.record(self.telemetry.get('pose'), event='failure', event_id=uuid4().hex, failure=reason)

        def save():
            try:
                path = self.snapshot()
                self.add_log('info', '复盘', f'已保存失败前 60 秒内的轨迹：{path.name}')
            except (OSError, ValueError) as exc:
                self.add_log('warn', '复盘', f'失败快照保存失败：{exc}')

        # Keep disk writes off the single ROS executor.
        threading.Thread(target=save).start()

    def snapshot(self):
        with self.snapshot_lock:
            return self._write_snapshot()

    def _write_snapshot(self):
        now = self.wall_time()
        path = self.recorder.snapshot(self.map_dir, now=now)
        # Recorder uses the OS clock for its filename even with an explicit sample cutoff.
        if self.clock_offset_s:
            stamp = datetime.fromtimestamp(now, timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
            path = path.rename(path.with_name(f'flight_{stamp}.jsonl'))
        return path

    def preflight_report(self, *, cached=False):
        now = time.monotonic()
        with self.lock:
            if cached and now - self._preflight_at < 1.:
                return self._preflight
            if now - self._disk_at >= 5.:
                try:
                    self._free_gb = shutil.disk_usage(self.map_dir).free / 2**30
                except OSError:
                    self._free_gb = None
                self._disk_at = now
            free = self._free_gb
            tf = self.telemetry['pose'] is not None
            lidar = now - self.last_scan_rx < 2.5
            camera = now - self.last_cam_rx < 3.
            bat = self.diagnostics['battery_v']
            low = bat is not None and bat < 10.8
            dds = os.environ.get('ROS_LOCALHOST_ONLY') == '1'
            self._os_time()
            aligned = self.clock_synced or bool(self.clock_offset_s)
            checks = {
                'tf': dict(ok=tf, detail='定位TF正常' if tf else '等待TF树'),
                'lidar': dict(ok=lidar, detail='雷达在线' if lidar else '雷达无数据'),
                'camera': dict(ok=camera, detail='收到彩色帧' if camera else '等待彩色帧'),
                'nav2': dict(ok=self.nav_ready, detail='导航接口可用' if self.nav_ready else '等待导航接口'),
                'battery': dict(ok=not low, warn=low, detail='未读取' if bat is None else f'{bat:.1f}V'),
                'clock': dict(ok=aligned, detail='时钟已对齐' if aligned else 'RTC未同步'),
                'disk': dict(ok=free is not None and free >= 1.,
                             detail='无法读取磁盘' if free is None else f'剩余 {free:.1f}GB'),
                'dds': dict(ok=dds, detail='本地回环锁定' if dds else 'WiFi组播未隔离'),
            }
            failed = sum(not v['ok'] for v in checks.values())
            self._preflight = dict(ok=not failed, checks=checks,
                ready_label=f'需关注 ({failed}项)' if failed else '整备就绪',
                clock_mode='offset' if self.clock_offset_s else 'os',
                clock_status='synced' if self.clock_synced else 'virtual_synced' if aligned else 'unsynced')
            self._preflight_at = now
            return self._preflight

    def add_log(self, level, tag, msg):
        if level not in ('info', 'warn', 'error', 'recovery'):
            level = 'info'
        with self.lock:
            now = self.wall_time()
            if self.logs:
                last = self.logs[-1]
                if last['tag'] == tag and last['msg'] == msg and now - last['ts'] < 2.5:
                    return
            self.log_seq += 1
            self.logs.append(dict(id=self.log_seq, ts=round(now, 2),
                                  time=time.strftime('%H:%M:%S', time.localtime(now)),
                                  level=level, tag=tag, msg=msg))

    def _surface_status(self):
        status = ('airborne' if self.handling_state == 'airborne' else
                  'desk_edge' if self.desk_edge else 'needs_reset' if self.dirty_from_carry else 'floor_ok')
        self.diagnostics.update(surface_status=status, surface_warning=SURFACE_WARNINGS[status])

    def floor_drop(self, msg):
        with self.lock:
            self.desk_edge = msg.data > .18
            self._surface_status()

    def imu(self, msg):
        now = time.monotonic()
        if not self.use_sim_time and now - self.last_imu < .1:
            return
        self.last_imu = now
        a, w = msg.linear_acceleration, msg.angular_velocity
        norm = math.hypot(a.x, a.y, a.z)
        gravity = norm / 9.80665 if self.use_sim_time or norm > 3. else norm
        tilt = math.degrees(math.acos(min(1., abs(a.z) / max(norm, .001))))
        tilted = tilt > 16.
        overload = gravity - 1.
        if self.use_sim_time:
            # At 50 Hz, use a rolling 100 ms vote instead of subsampling by wall time.
            self.sim_tilt.append(tilted)
            # A drive impulse can mimic both tilt and overload. Only vertical
            # overload, loss of gravity or roll/pitch rate warrant an immediate stop.
            if tilted:
                overload = abs(a.z) / 9.80665 - 1.
            tilted = sum(self.sim_tilt) >= 3
        carried = tilted or max(overload, 1. - gravity) > .22 or math.hypot(w.x, w.y) > .65
        with self.lock:
            lifted = carried and self.handling_state != 'airborne'
            self.handling_state = 'airborne' if carried else 'floor_ok'
            if lifted:
                self.last_lift = now
                if self.mode == 'mapping' and (self.map_rev or not self.cold_boot_unmapped):
                    self.dirty_from_carry = True
            self._surface_status()
            active = self.explore.get('state') in ACTIVE_EXPLORATION
        if lifted and active:
            self.ros.teleop_pub.publish(Twist())
            self.ros.explore_clients['stop'].call_async(Trigger.Request())
            self.add_log('warn', '安全', '检测到小车被人工拿起/大幅倾斜，已自动暂停建图防止空中废图重叠；落地放稳后请点「清空地图重绘」或直接开始建图')

    def scan(self, msg):
        if not len(msg.ranges):
            return
        now = time.monotonic()
        self.last_scan_rx = now
        if now - self.last_scan < .25:
            return
        self.last_scan = now
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        geometry = (ranges.size, msg.angle_min, msg.angle_increment)
        if geometry != self.scan_geometry:
            angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
            angles = np.abs((angles + np.pi) % (2 * np.pi) - np.pi)
            self.front_mask, self.rear_mask = angles <= .52, angles >= 2.35
            self.scan_geometry = geometry
        valid = (np.isfinite(ranges) & (ranges > 0) & (ranges >= msg.range_min)
                 & (ranges <= msg.range_max))

        def minimum(mask):
            value = float(ranges.min(where=mask, initial=np.inf))
            return value if math.isfinite(value) else None

        nearest = minimum(valid)
        front, rear = minimum(valid & self.front_mask), minimum(valid & self.rear_mask)
        with self.lock:
            self.diagnostics.update(min_scan_m=nearest, front_clear_m=front, rear_clear_m=rear)

    def _translation_target(self):
        state = self.explore.get('state')
        if state in ('EXPLORING', 'RETURNING') or (
                state == 'RECOVERING' and self.explore.get('reason') == 'escape step'):
            return self.explore.get('target')

    def _active_plan(self):
        if self.estop or not self.plan:
            return []
        if self.mode == 'localization':
            nav = self.telemetry['nav']
            start = nav.get('nav_started') if nav['status'] == 'NAVIGATING' else None
        elif 'nav_started' in self.explore:
            # /plan and /explore/status can arrive in either order for a short goal.
            start = self.explore['nav_started']
        else:
            return self.plan if self._translation_target() else []
        return self.plan if start is not None and self.plan_stamp >= start else []

    def _diagnostics_snapshot(self):
        d = self.diagnostics.copy()
        now = time.monotonic()
        if now - self.last_cmd_rx > .5:  # Match the mux input timeout; missing is not zero.
            d.update(cmd_vx=None, cmd_wz=None)
        if now - self.last_bpu_rx > 1.5:
            d.update(persons=0, nearest_person_m=None)
        person, front, nearest = d['nearest_person_m'], d['front_clear_m'], d['min_scan_m']
        if self.estop:
            d['blocked_reason'] = '急停已按下'
        elif person is not None and person < 1.3:
            d['blocked_reason'] = f'前方检测到行人，距离 {person:.2f} m'
        elif front is not None and front < .20:
            d['blocked_reason'] = f'防撞提示：前方雷达测距仅 {front:.2f} m'
        elif nearest is not None and nearest < .16:
            d['blocked_reason'] = f'最近雷达回波仅 {nearest:.2f} m，留意侧后方和拐角'
        elif self.mode == 'mapping' and self._translation_target() and self.explore.get('nav_started', 0) is None:
            d['blocked_reason'] = '正在取消当前导航'
        elif self._active_plan() and not (d['cmd_vx'] or d['cmd_wz']):
            if self.plan_block_reason:
                d['blocked_reason'] = self.plan_block_reason
            else:
                d['blocked_reason'] = ('已有路径，暂无新速度指令' if d['cmd_vx'] is None
                                       else '已有路径，当前速度指令为零')
        for key in ('min_scan_m', 'front_clear_m', 'rear_clear_m'):
            if d[key] is not None:
                d[key] = round(d[key], 2)
        return d

    def telemetry_json(self):
        with self.lock:
            nav = self.telemetry.get('nav', {'status': 'IDLE'})
            data = {'pose': self.telemetry.get('pose'),
                    'nav': nav.copy() if isinstance(nav, dict) else nav,
                    'sim_time': self.telemetry.get('sim_time'),
                    'mode': self.mode, 'map_rev': self.map_rev, 'map_ready': bool(self.map_frame),
                    'can_switch_mode': self.stack_cmd is not None,
                    'active_map': self.active_map,
                    'explore': self.explore, 'plan': self._active_plan(),
                    'logs': list(self.logs)[-40:], 'diagnostics': self._diagnostics_snapshot(),
                    'gaze': self.telemetry.get('gaze'), 'estop': self.estop,
                    'recorder': {'seconds': 60, 'samples': len(self.recorder.samples)}}
        data['preflight'] = self.preflight_report(cached=True)
        return json.dumps(data, ensure_ascii=False, separators=(',', ':'))

    def map_available(self, prefix):
        # Custom map-server-only clients still consume the original YAML/PGM pair.
        if not self.require_posegraph:
            return prefix.with_suffix('.yaml').is_file() and prefix.with_suffix('.pgm').is_file()
        files = (prefix.with_suffix(ext) for ext in ('.yaml', '.pgm', '.posegraph', '.data'))
        try:
            return all(p.is_file() and p.stat().st_size > 0 for p in files)
        except FileNotFoundError:  # A save may be replaced while the list is being read.
            return False

    def _validate_map_name(self, map_name):
        if not isinstance(map_name, str) or not re.fullmatch(r'[A-Za-z0-9_-]+', map_name):
            raise ValueError('invalid map_name')
        prefix = self.map_dir / map_name
        if not self.map_available(prefix):
            raise ValueError(f'map missing or incomplete: {map_name}')
        return prefix

    @contextmanager
    def stack_operation(self):
        # Never queue motion or a second restart behind an in-progress shutdown.
        if not self.stack_lock.acquire(blocking=False):
            raise RuntimeError('stack restart in progress')
        try:
            yield
        finally:
            self.stack_lock.release()

    def start_stack(self, *, recovery=False):
        if not self.stack_cmd:
            return
        with self.stack_lock:
            if self.stack is not None:
                if self.stack.poll() is None:
                    return
                self.stop_stack()  # A dead launch parent need not mean an empty group.
            base = list(self.stack_cmd) if isinstance(self.stack_cmd, (list, tuple)) else shlex.split(
                self.stack_cmd, posix=(os.name != 'nt'))
            prefix = str(self.map_dir / (self.active_map if self.mode == 'localization' and self.active_map else 'lab_map'))
            cmd = base + [self.mode, prefix]
            kwargs = {'start_new_session': True} if os.name == 'posix' else {}
            if recovery:
                kwargs['env'] = dict(os.environ, EXPLORE_AUTOSTART='false',
                                     WHEELTEC_LOCALHOST_ONLY='1', ROS_LOCALHOST_ONLY='1')
            self.stack = subprocess.Popen(cmd, **kwargs)

    @staticmethod
    def _group_alive(proc):
        try:
            os.killpg(proc.pid, 0)
        except ProcessLookupError:
            return False
        return True

    def stop_stack(self):
        with self.stack_lock:
            proc = self.stack
            if proc is None:
                return
            if os.name == 'posix':
                # Only signal the group we launched, starting with a live owner.
                if proc.poll() is None:
                    for sig, timeout in ((signal.SIGINT, 5.), (signal.SIGTERM, 3.), (signal.SIGKILL, 2.)):
                        try:
                            if self.use_sim_time and sig == signal.SIGINT:
                                # Let ros2 launch drain the Gazebo bridge before escalation.
                                proc.send_signal(sig)
                            else:
                                os.killpg(proc.pid, sig)
                        except ProcessLookupError:
                            break
                        deadline = time.monotonic() + timeout
                        while proc.poll() is None or self._group_alive(proc):
                            if time.monotonic() >= deadline:
                                break
                            time.sleep(.05)
                        else:
                            break
                if self._group_alive(proc):
                    raise RuntimeError('stack process group still active; cannot restart or change clock')
            elif proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=2.0)
            if proc.poll() is None:
                raise RuntimeError('stack did not stop')
            self.stack = None

    def _align_stopped_clock(self):
        epoch = self.wall_time()
        # ROS 2 builtin_interfaces/Time.sec is signed int32. Never step a simulator host.
        if self.use_sim_time or time.gmtime().tm_year >= 2025 or not MIN_EPOCH_S <= epoch < 2**31:
            return
        try:
            result = subprocess.run(['sudo', '-n', 'date', '-u', '-s', f'@{int(epoch)}'],
                                    timeout=2, capture_output=True)
        except (OSError, subprocess.TimeoutExpired):
            result = None
        if result is not None and result.returncode == 0:
            self.clock_offset_s = 0.
            self.clock_synced = True
            self.add_log('info', '系统', '已与浏览器静默同步车端系统时钟')
        else:
            self.add_log('warn', '系统', '系统校时未成功，继续使用浏览器时间')

    def _reset_stack_state(self):
        # The web node outlives the managed stack, including its cached transforms.
        if self.ros is not None:
            self.ros.tf.clear()
        with self.lock:
            self.telemetry.update(pose=None, gaze=None, nav={'status': 'IDLE'})
            self.nav_ready = False
            self.last_scan_rx = self.last_cam_rx = self.last_bpu_rx = self._preflight_at = -math.inf
            self.last_cmd_rx = -math.inf
            self.plan, self.explore = [], {}
            self.map_signature, self.map_frame = None, b''
            self.cold_boot_unmapped = self.mode == 'mapping' and not self.use_sim_time
            self.dirty_from_carry = self.desk_edge = False
            self._surface_status()

    def self_heal(self, client_ms=None):
        if not self.stack_cmd:
            raise RuntimeError('self-heal requires a managed stack')
        with self.stack_operation():
            if (self.telemetry['nav']['status'] == 'NAVIGATING' or
                    self.explore.get('state') not in (None, '', 'IDLE', 'STOPPED', 'COMPLETED')):
                raise RuntimeError('请先停止导航或探索，再进行一键整备')
            if client_ms is not None:
                self.sync_clock(client_ms)
            self.add_log('recovery', '系统', '正在停止本控制台管理的进程组，核对时钟并重启…')
            if self.ros is not None:
                self.ros.teleop_pub.publish(Twist())
            self.stop_stack()
            self._align_stopped_clock()
            self._reset_stack_state()
            self.start_stack(recovery=True)
            return {'ok': True}

    def switch_mode(self, mode, map_name=None):
        if not self.stack_cmd:
            raise RuntimeError('mode switching is not enabled')
        if mode not in ('mapping', 'localization'):
            raise ValueError('mode must be mapping or localization')
        if mode == 'localization':
            self._validate_map_name(map_name)
        else:
            map_name = None
        with self.stack_operation():
            if self.estop:
                raise RuntimeError('release E-Stop before switching mode')
            if self.explore.get('state') in ACTIVE_EXPLORATION | {'SAVING'}:
                raise RuntimeError('请先停止探索或等待地图保存结束，再切换模式')
            if self.telemetry.get('nav', {}).get('status') == 'NAVIGATING':
                raise RuntimeError('cancel active navigation goal before switching mode')
            self.stop_stack()
            with self.lock:
                self.mode = mode
                self.active_map = map_name
            self._reset_stack_state()
            self.start_stack()
            self.add_log('info', '系统', '切换至定位导航模式' if mode == 'localization' else '切换至建图模式')
            return {'ok': True, 'mode': self.mode, 'active_map': self.active_map}

    def motion_command(self, kind, data):
        with self.stack_operation():
            self.ros.command(kind, data)

    def reset_map(self):
        # Run on the web worker, never the ROS executor that delivers the response.
        with self.stack_operation():
            if self.mode != 'mapping':
                raise ValueError('reset_map requires mapping mode')
            last_lift = self.last_lift
            if self.handling_state == 'airborne':
                raise RuntimeError('请先将小车放稳')
            if self.telemetry['nav']['status'] == 'NAVIGATING':
                self.ros.command('cancel', {})
            self.ros.teleop_pub.publish(Twist())
            client = self.ros.explore_clients['reset_map']
            if not client.service_is_ready():
                raise RuntimeError('/explore/reset_map is not ready')
            done = threading.Event()
            future = client.call_async(Trigger.Request())
            future.add_done_callback(lambda _: done.set())
            if not done.wait(.3):
                future.cancel()
                raise RuntimeError('清空地图超时，请检查建图服务')
            result = future.result()
            if not result.success:
                raise RuntimeError(result.message or '清空地图失败')
            with self.lock:
                self.map_signature, self.map_frame, self.plan = None, b'', []
                self.cold_boot_unmapped = False
                self.dirty_from_carry = self.last_lift != last_lift
                self._surface_status()
            self.add_log('recovery', '建图', '已彻底清空历史栅格、深度关键帧与里程计漂移，当前地面原点已归零重绘')
            return {'ok': True}

    def prepare_motion(self, *, exploring=False):
        if self.handling_state == 'airborne':
            raise RuntimeError('请先将小车放稳')
        if self.cold_boot_unmapped or (exploring and self.dirty_from_carry):
            # A stop from another console during reset supersedes this motion request.
            before = self.stop_seq
            self.reset_map()
            return before == self.stop_seq and not self.estop and not self.dirty_from_carry
        return True

    def map(self, msg):
        if len(msg.data) <= 1:  # SLAM replaces its latched map with a blank on reset.
            return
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
            self.cold_boot_unmapped = False
            self.map_rev += 1
            self.map_signature = signature
            self.map_frame = struct.pack('<BIIIffff', 1, self.map_rev, msg.info.width,
                msg.info.height, msg.info.resolution, origin.position.x, origin.position.y,
                yaw) + png.tobytes()

    @staticmethod
    def clearance_frame(revision, signature, clearance, stop):
        # Same distance field and free-cell thresholds as Planner.reachability.
        width, height, res = signature[:3]
        grid = np.frombuffer(signature[-1], np.int8).reshape(height, width)
        distance = cv2.distanceTransform((grid < 50).astype(np.uint8), cv2.DIST_L2, 5)*res
        free = (grid >= 0) & (grid < 50)
        overlay = np.zeros((height, width, 4), np.uint8)
        overlay[free & (distance < stop)] = (44, 183, 249, 105)
        overlay[free & (distance < clearance)] = (73, 76, 221, 160)
        ok, png = cv2.imencode('.png', overlay)
        if not ok:
            raise RuntimeError('净空图层编码失败')
        return struct.pack('<BIff', 3, revision, clearance, stop) + png.tobytes()

    def camera_compressed(self, msg):
        if bytes(msg.data[:2]) != b'\xff\xd8' or bytes(msg.data[-2:]) != b'\xff\xd9':
            return
        now = self.last_cam_rx = time.monotonic()
        if not self.camera_clients or now-self.last_camera_encode < .1:
            return
        payload = bytes(msg.data)
        with self.lock:
            self.camera_frame = b'\x02' + payload
            self.camera_stamp = now
            self.last_camera_encode = now
            self.last_compressed_camera = now

    def camera(self, msg):
        if (not msg.width or not msg.height or msg.encoding.lower() not in ('rgb8', 'bgr8')
                or msg.step < msg.width*3 or len(msg.data) != msg.step*msg.height):
            return
        now = self.last_cam_rx = time.monotonic()
        if (not self.camera_clients or now-self.last_camera_encode < .1
                or now-self.last_compressed_camera < 1.0):
            return
        channels = 3
        raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width*channels]
        raw = raw.reshape(msg.height, msg.width, channels)
        if msg.encoding.lower() == 'rgb8':
            raw = cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
        ok, jpeg = cv2.imencode('.jpg', raw, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.lock:
                self.camera_frame = b'\x02' + jpeg.tobytes()
                self.camera_stamp = now
                self.last_camera_encode = now


def fresh_pose(tf, now_ns):
    # TF2 may return a cached transform long after the producer stopped.
    try:
        sample = tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
    except (TransformException, LookupError):
        return None
    stamp = sample.header.stamp
    if abs(now_ns - (stamp.sec * 10**9 + stamp.nanosec)) > 10**9:
        return None
    p, q = sample.transform.translation, sample.transform.rotation
    return [p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]


class RosBridge(Node):
    def __init__(self, bridge, compressed_only=False):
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
        self.create_subscription(String, '/explore/events', self.on_event, 20)
        self.create_subscription(String, '/explore/status', self.on_explore, 10)
        self.create_subscription(Log, '/rosout', self.on_rosout,
                                 QoSProfile(depth=30, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(LaserScan, '/scan', bridge.scan, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data_raw', bridge.imu, qos_profile_sensor_data)
        self.create_subscription(Float64, '/fusion/floor_drop_ratio', bridge.floor_drop, 5)
        self.create_subscription(String, '/perception/person_boxes', self.on_persons, 5)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 5)
        self.create_subscription(Float32, '/PowerVoltage', self.on_voltage, 5)
        self.create_subscription(NavPath, '/plan', self.on_plan, 5)
        # Create camera subscriptions once at init to avoid FastDDS + Python GIL deadlock
        # during dynamic create_subscription/destroy_subscription; callbacks exit in <1 us when idle.
        self.create_subscription(CompressedImage, '/camera/color/image_raw/compressed',
                                 bridge.camera_compressed, qos_profile_sensor_data)
        if not compressed_only:
            self.create_subscription(Image, '/camera/color/image_raw',
                                     bridge.camera, qos_profile_sensor_data)
        self.explore_clients = {name: self.create_client(Trigger, '/explore/'+name)
                                for name in ('start', 'stop', 'save_map', 'reset_map')}
        self.create_timer(.1, self.tick)
        self.create_timer(1., self.check_nav_ready)

    def check_nav_ready(self):
        self.bridge.nav_ready = bool(self.action.server_is_ready())

    def on_event(self, msg):
        try:
            event = json.loads(msg.data)
        except json.JSONDecodeError:
            event = msg.data
        if isinstance(event, str):
            event = {'msg': event}
        if isinstance(event, dict) and isinstance(event.get('msg'), str) and event['msg'].strip():
            self.bridge.add_log(event.get('level', 'info'), event.get('tag') or '探索', event['msg'])
            self.bridge.last_event = (time.monotonic(), event['msg'])

    def on_explore(self, msg):
        try:
            status = json.loads(msg.data)
        except json.JSONDecodeError:
            status = {'state': msg.data}
        if not isinstance(status, dict):
            return
        b = self.bridge
        with b.lock:
            previous, b.explore = b.explore, status
            # Older explorers have no action timestamp. Drop their cache at target changes.
            if b.mode == 'mapping' and 'nav_started' not in status and (
                    not b._translation_target() or status.get('target') != previous.get('target')):
                b.plan = []
        if all(previous.get(k) == status.get(k) for k in ('state', 'reason', 'recovery_level', 'wait_cause', 'target')):
            return
        state, reason = status.get('state'), status.get('reason')
        if not isinstance(state, str) or (reason is not None and not isinstance(reason, str)):
            return
        recovery = status.get('recovery_level', 0)
        # A terminal reason persists through SAVING -> COMPLETED.
        if (reason in ('clear', 'wait tf', 'action failed, replanning', 'planner rejected, waiting for clearance',
                       'startup spin blocked', 'invalid goal') or
                (reason in ('return blocked', 'no viewpoint') and previous.get('reason') != reason)):
            b.failure(reason)
        # A new target can be rejected before the next 10 Hz sample.
        if status.get('target') and status['target'] != previous.get('target') and reason != 'clear':
            b.record(b.telemetry.get('pose'), event='goal_sent')
        text = (EXPLORE_REASONS.get(reason) or status.get('decision')
                or EXPLORE_STATES.get(state, '探索状态更新'))
        if status.get('wait_cause') and status.get('decision'):
            text = status['decision']
        event, b.last_event = b.last_event, None
        if event and time.monotonic() - event[0] < 2.5 and event[1] in (text, status.get('decision')):
            return
        level = 'info'
        if recovery and recovery != previous.get('recovery_level'):
            level, text = 'recovery', f'脱困等级 {recovery}：{text}'
        elif reason in ('planner rejected, waiting for clearance', 'action failed, replanning'):
            level = 'recovery'
        elif reason == 'waiting for clearance':
            level = 'warn'
        elif state == 'STOPPED' and reason and reason != 'operator stop':
            level = 'error'
        if state == 'COMPLETED' and reason == 'operator save':
            text = '地图已保存'
        elif state in ('RETURNING', 'SAVING') and reason in EXPLORE_REASONS:
            text += '，' + EXPLORE_STATES[state]
        b.add_log(level, '探索', text)

    def on_rosout(self, msg):
        node = msg.name.rsplit('.', 1)[-1].rsplit('/', 1)[-1]
        if node not in ROSOUT_NODES or msg.level < LoggingSeverity.WARN:
            return
        text = msg.msg.lower()
        if node == 'collision_monitor':
            if 'stopzone' in text or 'stopping robot' in text:
                self.bridge.add_log('warn', '安全', '触发近距防撞停障区，已请求停车')
            elif 'slowdownzone' in text:
                self.bridge.add_log('info', '安全', '进入近距减速区，自动限速通过')
            return
        for phrases, translation in NAV_WARNINGS:
            if any(phrase in text for phrase in phrases):
                self.bridge.add_log('warn', '导航', translation)
                if node == 'controller_server' and ('detected collision ahead' in text or
                                                    'unable to transform robot pose into global plan' in text):
                    self.bridge.plan_block_reason = translation
                if 'collision ahead' in text:
                    self.bridge.record(self.bridge.telemetry.get('pose'), event='collision_prediction', detail=msg.msg[:360])
                elif 'transform' in text or 'extrapolation' in text:
                    self.bridge.record(self.bridge.telemetry.get('pose'), event='tf_error', detail=msg.msg[:360])
                elif 'acknowledge goal request' in text:
                    self.bridge.record(self.bridge.telemetry.get('pose'), event='action_ack_timeout', detail=msg.msg[:360])
                return

    def on_persons(self, msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        boxes = data.get('boxes') if isinstance(data, dict) else data
        if not isinstance(boxes, list):
            return
        depths = [box.get('depth_m') for box in boxes if isinstance(box, dict)]
        nearest = min((d for d in depths if isinstance(d, (int, float)) and 0 < d < math.inf),
                      default=None)
        with self.bridge.lock:
            self.bridge.last_bpu_rx = time.monotonic()
            self.bridge.diagnostics.update(persons=len(depths), nearest_person_m=nearest)

    def on_cmd_vel(self, msg):
        with self.bridge.lock:
            self.bridge.last_cmd_rx = time.monotonic()
            self.bridge.diagnostics.update(cmd_vx=round(msg.linear.x, 2), cmd_wz=round(msg.angular.z, 2))

    def on_voltage(self, msg):
        with self.bridge.lock:
            self.bridge.diagnostics['battery_v'] = msg.data if math.isfinite(msg.data) else None

    def on_plan(self, msg):
        poses = msg.poses
        if len(poses) > 200:
            poses = poses[::math.ceil(len(poses)/200)]
        stamp = stamp_seconds(msg.header.stamp)
        b = self.bridge
        with b.lock:
            if b.plan and stamp < b.plan_stamp:
                return
            b.plan_stamp, b.plan_block_reason = stamp, ''
            b.plan = [[p.pose.position.x, p.pose.position.y] for p in poses]

    def tick(self):
        now = self.get_clock().now().nanoseconds
        pose = fresh_pose(self.tf, now)
        if (pose is None) != (self.bridge.telemetry['pose'] is None):
            self.bridge._preflight_at = -math.inf
        self.bridge.telemetry['pose'] = pose
        self.bridge.telemetry['gaze'] = [*pose, 1.0193, 2.4] if pose else None
        self.bridge.telemetry['sim_time'] = now / 1e9
        self.bridge.record(pose, ros_time=now / 1e9)

    @staticmethod
    def number(data, key):
        value = float(data[key])
        if not math.isfinite(value):
            raise ValueError(f'{key} must be finite')
        return value

    def command(self, kind, data):
        b = self.bridge
        if kind == 'reset_map':
            return b.reset_map()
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
            b.telemetry['nav'] = dict(status='NAVIGATING', goal=[x, y, yaw],
                                      nav_started=stamp_seconds(goal.pose.header.stamp))
            b.record(b.telemetry.get('pose'), event='goal_sent')
            self.action.send_goal_async(goal, feedback_callback=self.on_feedback).add_done_callback(
                self.on_goal_response)
            b.add_log('info', '导航', f'发送定点导航目标 ({x:.2f}, {y:.2f})')
        elif kind == 'cancel':
            self.cancel_requested = True
            if b.telemetry['nav']['status'] == 'NAVIGATING':
                b.telemetry['nav']['nav_started'] = None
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
            if (msg.linear.x or msg.angular.z) and b.mode == 'mapping' and not b.prepare_motion():
                return
            self.teleop_pub.publish(msg)
        elif kind == 'estop':
            engaged = data.get('engaged')
            if not isinstance(engaged, bool):
                raise ValueError('engaged must be boolean')
            b.estop = engaged
            if engaged:
                b.stop_seq += 1
                # A mux lock blocks new commands; it does not brake the last Twist.
                self.teleop_pub.publish(Twist())
            self.estop_pub.publish(Bool(data=engaged))
            b.add_log('warn' if engaged else 'info', '安全', '按下紧急停车' if engaged else '解除紧急停车')
            if engaged:
                self.command('cancel', {})
                if self.bridge.explore.get('state') not in (None, 'IDLE', 'COMPLETED', 'STOPPED'):
                    self.explore_clients['stop'].call_async(Trigger.Request())
        elif kind == 'explore':
            action = data.get('action')
            if action == 'save':
                action = 'save_map'
            if b.mode != 'mapping' or action not in ('start', 'stop', 'save_map'):
                raise ValueError('invalid explore action for mode')
            if action == 'start' and b.estop:
                raise ValueError('E-Stop is engaged')
            client = self.explore_clients[action]
            if not client.service_is_ready():
                raise ValueError(f'/explore/{action} is not ready')
            if action == 'stop':
                b.stop_seq += 1
            if action == 'start' and not b.prepare_motion(exploring=True):
                return
            client.call_async(Trigger.Request())
            b.add_log('info', '探索', {'start': '开始全自动建图', 'stop': '停止自主建图',
                                     'save_map': '保存地图'}[action])
        else:
            raise ValueError('unknown command')

    def on_feedback(self, msg):
        self.bridge.telemetry['nav']['distance_remaining'] = msg.feedback.distance_remaining

    def on_goal_response(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.bridge.telemetry['nav']['status'] = 'FAILED'
                self.bridge.add_log('warn', '导航', 'Nav2 拒绝了定点导航目标')
                self.bridge.failure('goal rejected')
                return
            self.goal_handle = handle
            if self.cancel_requested:
                handle.cancel_goal_async()
            handle.get_result_async().add_done_callback(self.on_goal_result)
        except Exception:
            self.bridge.telemetry['nav']['status'] = 'FAILED'
            self.bridge.add_log('error', '导航', '未能获取 Nav2 目标响应')
            self.bridge.failure('goal response error')

    def on_goal_result(self, future):
        status = future.result().status
        self.bridge.plan = []
        self.bridge.telemetry['nav']['status'] = {4: 'SUCCEEDED', 5: 'CANCELED'}.get(status, 'FAILED')
        if status == 4:
            now = self.get_clock().now().nanoseconds
            pose = fresh_pose(self.tf, now)
            self.bridge.telemetry['nav']['result_pose'] = pose
            self.bridge.telemetry['nav']['result_time'] = now / 1e9
            self.bridge.record(pose, event='goal_complete')
        elif status != 5:
            self.bridge.failure('goal failed')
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

    @app.get('/api/preflight')
    def preflight():
        return bridge.preflight_report()

    @app.post('/api/preflight')
    def sync_clock(data: dict):
        try:
            bridge.sync_clock(data.get('client_ms'))
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return bridge.preflight_report()

    @app.post('/api/self_heal')
    async def self_heal(data: dict = None):
        try:
            return await asyncio.to_thread(bridge.self_heal, (data or {}).get('client_ms'))
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        except (ValueError, OSError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post('/api/reset_map')
    def reset_map():
        try:
            return bridge.reset_map()
        except (ValueError, RuntimeError) as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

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
                               if bridge.map_available(p))}

    @app.websocket('/ws')
    async def websocket(ws: WebSocket):
        await ws.accept()
        bridge.clients.add(ws)
        ws.map_rev = 0
        show_mask, mask_key = False, None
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
                        signature = bridge.map_signature
                        clearance, stop = bridge.explore.get('clearance_m'), bridge.explore.get('stop_m')
                    if frame and ws.map_rev != rev:
                        await ws.send_bytes(frame)
                        ws.map_rev = rev
                    if (show_mask and frame and clearance and stop and
                            mask_key != (rev, clearance, stop)):
                        await ws.send_bytes(bridge.clearance_frame(rev, signature, clearance, stop))
                        mask_key = (rev, clearance, stop)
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
                        elif kind == 'clearance':
                            show_mask = data.get('enabled') is True
                            mask_key = None
                        elif kind == 'clear_logs':
                            with bridge.lock:
                                bridge.logs.clear()
                                bridge.last_event = None
                        elif kind == 'snapshot':
                            path = await asyncio.to_thread(bridge.snapshot)
                            await ws.send_json({'snapshot': path.name})
                        elif kind == 'sync_clock':
                            bridge.sync_clock(data.get('client_ms'))
                        elif kind == 'self_heal':
                            await asyncio.to_thread(bridge.self_heal, data.get('client_ms'))
                        elif (kind == 'reset_map' or (kind == 'explore' and data.get('action') == 'start')
                              or (kind == 'teleop' and bridge.cold_boot_unmapped)):
                            await asyncio.to_thread(bridge.motion_command, kind, data)
                        elif kind in ('goal', 'teleop') or (kind == 'explore' and data.get('action') != 'stop'):
                            bridge.motion_command(kind, data)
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
    parser.add_argument('--compressed-camera', action='store_true')
    parser.add_argument('--require-posegraph', action='store_true',
                        help='Only offer non-empty YAML/PGM/posegraph/data sets for SLAM localization')
    parser.add_argument('--stack-cmd', default=None)
    parser.add_argument('--active-map', default=None)
    args = parser.parse_args()
    static_dir = Path(args.static_dir)
    if not static_dir.is_absolute():
        static_dir = Path(__file__).parent / static_dir

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:='+str(args.use_sim_time).lower()],
               signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    bridge = Bridge(None, args.mode, args.map_dir, stack_cmd=args.stack_cmd,
                    active_map=args.active_map, use_sim_time=args.use_sim_time,
                    require_posegraph=args.require_posegraph)
    ros = RosBridge(bridge, compressed_only=args.compressed_camera)
    bridge.ros = ros
    executor = SingleThreadedExecutor()
    executor.add_node(ros)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        import uvicorn
        uvicorn.run(create_app(bridge, static_dir), host=args.host, port=args.port)
    finally:
        try:
            bridge.stop_stack()
        finally:
            executor.shutdown()
            thread.join()
            ros.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
