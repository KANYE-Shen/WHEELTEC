"""Stage 1 exploration and shared pedestrian route costs. Nav2 owns every motion."""
import json
from math import atan2, cos, hypot, pi, remainder, sin
import signal

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Twist
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap, SaveMap
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from robot_localization.srv import SetPose
from sensor_msgs.msg import LaserScan, PointCloud2
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from .esdf_planner import (AstraCoverage, FOV, Geometry, Planner, STOP_CLEARANCE,
                           TRANSIT_CLEARANCE, pedestrian_centres)


def yaw(q):
    return atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class RouteMap(Node):
    "Common input to Nav2's global planner. Never modify the saved map."
    planner = map_msg = None
    recovery_level = 0
    yield_horizon = 0.  # During mapping Explorer owns the yield decision.

    def __init__(self, name):
        super().__init__(name)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.routes = self.create_publisher(OccupancyGrid, '/explore/navigation_map',
                                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def pose(self):
        try:
            tf = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return None
        # Latest-common-time lookup can succeed on stale data after a TF stall.
        stamp = tf.header.stamp
        if self.now() - (stamp.sec + stamp.nanosec * 1e-9) > .4:
            return None
        t = tf.transform
        return t.translation.x, t.translation.y, yaw(t.rotation)

    def on_map(self, msg):
        m = msg.info
        p = m.origin.position
        self.grid = np.frombuffer(msg.data, np.int8).reshape(m.height, m.width)
        self.g = Geometry(self.grid.shape, m.resolution, (p.x, p.y, yaw(m.origin.orientation)))
        self.map_msg = msg
        self.publish_routes()

    def publish_routes(self):
        # Keep /map immutable, including when restoring the overlay without a new SLAM update.
        msg = self.map_msg
        now = self.now()
        traffic = self.planner.traffic(self.g, now) if self.planner else None
        if traffic is not None:
            msg = OccupancyGrid(header=msg.header, info=msg.info, data=msg.data[:])
            routes = np.frombuffer(msg.data, np.int8).reshape(self.g.shape)
            cost = np.clip((STOP_CLEARANCE-traffic)*350, 0, 80)
            moving = self.planner.projected_cost(self.g, traffic, now, self.yield_horizon)
            if moving is not None:
                cost = np.maximum(cost, moving)
            lane = (cost > 0) & (routes >= 0) & (routes < 50)
            if self.recovery_level and (pose := self.pose()):
                # Relax only the synthetic traffic cost, never the underlying map.
                x, y = self.g.cells(*pose[:2])
                v, u = np.ogrid[:routes.shape[0], :routes.shape[1]]
                d2 = ((u-x)**2+(v-y)**2)*self.g.res**2
                lane &= d2 > .35**2
            routes[lane] = np.maximum(routes[lane], cost[lane].astype(np.int8))
        self.routes.publish(msg)

    def track(self, msg, pose):
        ranges = np.frombuffer(msg.ranges, np.float32)
        angles = msg.angle_min+msg.angle_increment*np.arange(ranges.size)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        self.planner.track(pose, pedestrian_centres(ranges, angles), stamp)
        return ranges, angles, stamp


class TrafficMap(RouteMap):
    "Cold reload: map_server publishes once, while pedestrian routes change."

    # One route refresh + one local costmap tick + one laser scan (seconds).
    yield_horizon = .5 + .2 + .1

    def __init__(self):
        super().__init__('traffic_map')
        self.planner = Planner()
        self.create_timer(.5, self.refresh)

    def scan(self, msg):
        if (pose := self.pose()):
            self.track(msg, pose)

    def refresh(self):
        if self.map_msg is not None and self.planner.pedestrians:
            self.publish_routes()


class Explorer(RouteMap):
    grid = None
    resetting = False

    def __init__(self):
        super().__init__('explorer_node')
        param = lambda name, value: self.declare_parameter(name, value).value
        self.options = {k: param(k, v) for k, v in dict(
            safe_clearance_m=.22, min_frontier_cells=4, min_uncovered_cells=12,
            target_astra_coverage=.85, gaze_enabled=True, gaze_cooldown_s=60.,
            gaze_min_range_m=.75, gaze_max_range_m=2.4).items()}
        self.timeout = param('explore_timeout_s', 220.)
        self.goal_timeout = param('goal_timeout_s', 30.)
        self.stuck = param('no_progress_timeout_s', 8.)
        self.auto_save = param('auto_save', True)
        self.go_home = param('return_to_start', False)
        self.prefix = param('map_save_prefix', '/tmp/wheeltec_map')
        self.saver = self.create_client(SaveMap, param('map_saver_service', '/map_saver_server/save_map'))
        self.graph = self.create_client(SerializePoseGraph, param('serialize_service', '/slam_toolbox/serialize_pose_graph'))
        # Use the replanning tree without blind reverse recovery.
        tree = param('navigation_bt', 'navigate_w_replanning_time.xml')
        self.nav_tree = get_package_share_directory('nav2_bt_navigator') + '/behavior_trees/' + tree
        self.clearers = [self.create_client(ClearEntireCostmap, f'/{name}_costmap/clear_entirely_{name}_costmap')
                         for name in ('global', 'local')]
        self.reset_ground = self.create_client(Trigger, '/fusion/reset_ground')
        self.reset_fusion = self.create_client(Trigger, '/fusion/reset')
        self.reset_slam = self.create_client(Trigger, '/slam_toolbox/reset')
        self.set_pose = self.create_client(SetPose, '/set_pose')
        self.brake = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.cold_boot_unmapped = not self.get_parameter('use_sim_time').value
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.spin = ActionClient(self, Spin, '/spin')
        self.events = self.create_publisher(String, '/explore/events', 20)
        self.status = self.create_publisher(String, '/explore/status', 10)
        self.cone = self.create_publisher(Marker, '/explore/gaze_cone', 5)
        self.latency = self.create_publisher(Float64, '/explore/plan_ms', 10)
        self.create_subscription(LaserScan, '/fusion/floor_ranges', self.floor, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/fusion/static_points', self.cloud, qos_profile_sensor_data)
        self.create_subscription(String, '/perception/person_boxes', self.people, 5)
        self.create_subscription(Bool, '/e_stop', self.estop,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Reset awaits service replies; leave the default group free for them and E-stop.
        commands = ReentrantCallbackGroup()
        self.create_service(Trigger, '/explore/start', self.start, callback_group=commands)
        self.create_service(Trigger, '/explore/reset_map', self.reset_map, callback_group=commands)
        self.create_service(Trigger, '/explore/stop', self.stop)
        self.create_service(Trigger, '/explore/save_map', self.save)
        self.state, self.reason, self.saved = 'IDLE', '', ''
        self.estopped = False
        self.last_decision_zh, self.last_event = '等待启动探索', None
        self.event = None
        self.target = self.plan = self.home = None
        self.cover = AstraCoverage()
        self.action = self.goal_handle = self.saving = None
        self.canceling = False
        self.near_until = self.dwell = self.next_plan = self.gazes = 0
        self.create_timer(.5, self.report)
        self.autostart = param('autostart', False)
        self.create_timer(.5, self.wait_for_start, callback_group=commands)
        self.create_timer(.5, self.recover)
        self.create_timer(.1, self.tick)

    def on_map(self, msg):
        if len(msg.data) <= 1:  # Forward SLAM's reset sentinel, never plan a sweep on it.
            self.routes.publish(msg)
            return
        if self.resetting:
            return
        self.cold_boot_unmapped = False
        super().on_map(msg)
        self.cover.align(self.g)

    def floor(self, msg):
        if self.grid is not None and (pose := self.pose()):
            self.cover.update(pose, msg.ranges)

    def cloud(self, msg):
        if self.grid is not None and msg.width and (pose := self.pose()):
            xy = np.ndarray((msg.width, 2), dtype='<f4', buffer=msg.data, strides=(msg.point_step, 4))
            self.cover.mark(pose, xy)

    def scan(self, msg):
        if self.home and (pose := self.pose()):
            ranges, angles, now = self.track(msg, pose)
            valid = np.where((ranges >= msg.range_min) & (ranges <= msg.range_max)
                             & (ranges > 0), ranges, np.nan)
            self.scan_time = now if np.isfinite(valid).any() else -np.inf
            self.planner.scan_edges(pose, valid, angles)

    def people(self, msg):
        depth = min((b['depth_m'] for b in json.loads(msg.data)['boxes']), default=np.inf)
        if depth < 1.3:
            self.near_until = self.now()+.7
            # An idle recovery is already paused by near_until in recover().
            # Only interrupt it if an action has actually started.
            if self.home and (self.state in ('STARTUP_SWEEP', 'EXPLORING', 'GAZING', 'ALIGNING', 'RETURNING')
                              or (self.state == 'RECOVERING' and self.action)):
                self.yield_to_person(f'检测到前方 {depth:.1f} m 处有行人，暂停避让')

    def yield_to_person(self, msg):
        if self.reason != 'pedestrian':
            # A pedestrian at departure does not invalidate a distant frontier.
            # Keep the usual deferral at the stop, and the restricted first exit.
            if self.state == 'EXPLORING' and self.target and self.planner.visits:
                distance = hypot(self.target[0]-self.last_pose[0], self.target[1]-self.last_pose[1])
                if self.reason != 'FRONTIER' or distance <= self.planner.far:
                    self.planner.deferred.append((*self.target[:2], self.now()+self.stuck))
            elif self.state == 'GAZING' and self.target:
                self.planner.record_gaze(self.target, self.now())
            self.cancel()
            self.transition('EXPLORING', 'pedestrian', decision=msg, level='warn')

    def report(self):
        if self.event and self.event != self.last_event:
            self.events.publish(String(data=json.dumps(self.event, ensure_ascii=False)))
            self.last_event = self.event
        data = dict(state=self.state, reason=self.reason, target=self.target,
                    nav_started=self.sent if self.action and self.translating and not self.canceling else None,
                    recovery_level=self.recovery_level, decision=self.last_decision_zh,
                    gaze_count=self.gazes, saved_prefix=self.saved,
                    clearance_m=self.plan.clearance_m if self.plan else self.options['safe_clearance_m'],
                    stop_m=self.plan.stop_m if self.plan else .32,
                    candidate_count=self.plan.candidate_count if self.plan else None)
        if self.reason == 'waiting for clearance':
            data['wait_cause'] = self.plan.wait_cause
        for key in ('coverage_ratio', 'astra_coverage_ratio', 'frontier_count', 'uncovered_count', 'plan_ms', 'gain_m2'):
            data[key] = getattr(self.plan, key, 0)
        self.status.publish(String(data=json.dumps(data, ensure_ascii=False)))
        if (pose := self.pose()):
            x, y, a = pose
            marker = Marker(type=Marker.LINE_STRIP, ns='astra')
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.pose.orientation.w = 1.
            marker.scale.x = .025
            marker.color.g, marker.color.b, marker.color.a = .85, 1., .9
            marker.points = [Point(x=x+r*cos(a+b), y=y+r*sin(a+b), z=.145)
                             for r, b in [(0, 0), (2.4, -FOV/2), (2.4, FOV/2), (0, 0)]]
            self.cone.publish(marker)

    def transition(self, state, reason='', target=None, *, decision=None, level='info', tag='探索'):
        self.state, self.reason, self.target = state, reason, target
        if state in ('STOPPED', 'COMPLETED', 'SAVING'):
            self.reset_recovery()
        if state == 'STOPPED':
            level = 'warn'
        elif state in ('SAVING', 'COMPLETED'):
            tag = '建图'
        if decision is None:
            decision = {
                'waiting for sensors and Nav2': '等待地图、定位和导航服务就绪',
                'startup spin blocked': '初始环视受阻，已停止探索',
                'operator stop': '已按指令停止探索', 'emergency stop': '急停已触发，已取消运动',
                'map or pose graph save failed': '地图或位姿图保存失败', 'save timed out': '保存地图超时',
                'invalid goal': '目标坐标异常，已停止探索', 'face viewpoint': '转向目标观察方向',
                'observing': '已到达，等待传感器更新', 'action failed, replanning': '导航受阻，重新选点',
                'waiting for clearance': '等待通道恢复畅通',
                'planner rejected, waiting for clearance': '导航快速中止，暂缓该目标并重新选点',
                'time budget': '探索时间已到', 'inspection complete': '可达区域巡检完成',
                'no viewpoint': '仍有待探边界，但没有满足净空、距离和视线条件的可用观察点',
                'returned': '已返回起点', 'return blocked': '返回起点受阻',
            }.get(reason, '探索结束')
            if state == 'SAVING':
                decision = '正在保存地图和位姿图' if reason == 'operator save' else decision+'，正在保存地图和位姿图'
            elif state == 'COMPLETED' and self.saved:
                prefix = '' if reason == 'operator save' else decision+'，'
                decision = prefix+'地图和位姿图已保存：'+self.saved
        self.last_decision_zh = decision
        self.event = dict(level=level, tag=tag, msg=decision)
        self.report()

    async def reset_map(self, _, response):
        if self.resetting:
            response.message = '正在清空地图'
            return response
        self.autostart = False
        self.cancel()
        self.brake.publish(Twist())
        self.saving = self.home = self.plan = self.planner = None
        self.recovery_level = self.gazes = 0
        self.saved = ''
        self.transition('IDLE', decision='正在清空地图与里程计', tag='建图')
        self.resetting = True
        pending = []
        # One wall-time budget, including when the simulation clock is stopped.
        timeout = self.create_timer(.28, lambda: [f.cancel() for f in pending if not f.done()],
                                    clock=Clock(clock_type=ClockType.STEADY_TIME))
        try:
            calls = [(self.reset_ground, Trigger.Request()), (self.reset_fusion, Trigger.Request())]
            if self.set_pose.service_is_ready():
                req = SetPose.Request()
                req.pose.header.frame_id = 'odom_combined'
                req.pose.header.stamp = self.get_clock().now().to_msg()
                req.pose.pose.pose.orientation.w = 1.
                calls.append((self.set_pose, req))
            calls.append((self.reset_slam, Trigger.Request()))
            for client, _ in calls:
                if not client.service_is_ready():
                    raise RuntimeError(f'{client.srv_name} is not ready')
            # Do not admit new scans until the old depth history and EKF origin are gone.
            for client, request in calls:
                pending.append(client.call_async(request))
                result = await pending[-1]
                if result is None or (isinstance(result, Trigger.Response) and not result.success):
                    raise RuntimeError(f'{client.srv_name}: {result.message if result else "timeout"}')
            pending = [c.call_async(ClearEntireCostmap.Request()) for c in self.clearers if c.service_is_ready()]
            for future in pending:
                if await future is None:
                    raise RuntimeError('清空代价地图超时')
            self.grid = self.map_msg = self.g = None
            self.cover = AstraCoverage()
            self.cold_boot_unmapped = False
            response.success = True
            response.message = '地图已清空，等待新的地面扫描'
            if self.state == 'IDLE':
                self.transition('IDLE', decision=response.message, tag='建图')
        except RuntimeError as exc:
            response.message = str(exc)
            self.transition('STOPPED', decision='重绘失败：'+response.message, tag='建图')
        finally:
            self.destroy_timer(timeout)
            self.resetting = False
        return response

    async def start(self, _, response):
        self.autostart = False
        if not self.estopped and not self.resetting and self.state in ('IDLE', 'COMPLETED', 'STOPPED') and (
                not self.action or (self.state == 'IDLE' and self.canceling)):
            if self.cold_boot_unmapped:
                reset = await self.reset_map(None, Trigger.Response())
                if not reset.success or self.estopped or self.state != 'IDLE':
                    response.message = reset.message if not reset.success else '启动已取消'
                    return response
            self.planner = Planner(**self.options)
            self.home = self.plan = None
            self.saved = ''
            self.gazes = self.dwell = self.next_plan = 0
            self.reject_count = self.recovery_level = 0
            self.scan_time = -np.inf
            self.quadrants = 4
            if self.grid is not None:
                self.cover.seen.fill(0)
            self.transition('STARTUP_SWEEP', 'waiting for sensors and Nav2')
            response.success = True
        response.message = self.state
        return response

    def cancel(self):
        if self.action and not self.canceling:
            self.canceling = True
            self.cancel_time = self.now()
            self.cancel_retried = False
            if self.goal_handle:
                self.goal_handle.cancel_goal_async()

    def estop(self, msg):
        self.estopped = msg.data
        if self.estopped and self.state not in ('IDLE', 'STOPPED', 'COMPLETED', 'SAVING'):
            self.cancel()
            self.transition('STOPPED', 'emergency stop')

    def stop(self, _, response):
        self.autostart = False
        self.cancel()
        self.saving = None
        self.transition('STOPPED', 'emergency stop' if self.estopped else 'operator stop')
        response.success = True
        return response

    def save(self, _, response):
        if self.grid is not None and not self.saving and not self.resetting:
            self.cancel()
            self.transition('SAVING', 'operator save')
            response.success = True
        response.message = self.state
        return response

    def store(self):
        if not self.saving:
            req = SaveMap.Request(map_topic='/map', map_url=self.prefix, image_format='pgm',
                                  map_mode='trinary', free_thresh=.19, occupied_thresh=.65)
            graph = SerializePoseGraph.Request(filename=self.prefix)
            self.saving = self.saver.call_async(req), self.graph.call_async(graph)
            self.save_time = self.now()
        elif all(f.done() for f in self.saving):
            image, graph = self.saving
            self.saving = None
            if image.result().result and graph.result().result == SerializePoseGraph.Response.RESULT_SUCCESS:
                self.saved = self.prefix
                self.transition('COMPLETED', self.reason)
            else:
                self.transition('STOPPED', 'map or pose graph save failed')
        elif self.now()-self.save_time > 10:
            self.saving = None
            self.transition('STOPPED', 'save timed out')

    def send(self, pose, state, target, reason):
        if not np.isfinite(target).all():
            self.transition('STOPPED', 'invalid goal')
            return
        self.translating = state in ('EXPLORING', 'RETURNING') or reason == 'escape step'
        turn = remainder(target[2]-pose[2], 2*pi)
        if self.translating:
            client, goal = self.nav, NavigateToPose.Goal()
            goal.behavior_tree = self.nav_tree
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            p = goal.pose.pose
            p.position.x, p.position.y = target[:2]
            p.orientation.z, p.orientation.w = sin(target[2]/2), cos(target[2]/2)
        else:
            client, goal = self.spin, Spin.Goal()
            goal.target_yaw = turn
            goal.time_allowance = Duration(seconds=self.goal_timeout).to_msg()
        self.sent_pose = self.last_pose = pose
        self.initial_turn = 0. if self.translating else None
        self.progress = self.sent = self.now()
        self.action = client.send_goal_async(goal)
        angle = turn*180/pi
        if state == 'RECOVERING':
            msg = {'escape step': '向开阔处短距离移出死角',
                   'escape turn': f'转向开阔处 {angle:.0f}°'}[reason]
            self.transition(state, reason, target, decision=f'L{self.recovery_level} 脱困：{msg}',
                            tag='脱困', level='recovery')
            return
        if state == 'STARTUP_SWEEP':
            msg = f'启动 360° 初始环视（剩余 {self.quadrants}/4 象限）'
        elif state == 'GAZING':
            msg = f'发现盲区疑似障碍，转向 {angle:.0f}° 用深度相机补扫确认'
        elif state == 'RETURNING':
            msg = '探索结束，正在返回起点'
        elif state == 'ALIGNING':
            msg = f'已到观察点，转向 {angle:.0f}° 补扫'
        else:
            name = {'FRONTIER': '前沿', 'COVERAGE': '补扫', 'TRANSIT': f'中转（净空 ≥{TRANSIT_CLEARANCE*100:.0f} cm）',
                    'RECHECK': '复查'}[reason]
            gain = f'预计可新扫 {self.plan.gain_m2:.2f} m²，' if self.plan.gain_m2 else ''
            msg = (f'选定{name}目标 ({target[0]:.2f}, {target[1]:.2f})，'
                   f'{gain}待探边界 {self.plan.frontier_count} 处，规划耗时 {self.plan.plan_ms:.0f}ms')
        self.transition(state, reason, target, decision=msg, tag='凝视' if state == 'GAZING' else '探索')

    def reset_recovery(self):
        self.reject_count = 0
        if self.recovery_level:
            self.recovery_level = 0
            self.publish_routes()

    def escalate(self, cause, now):
        self.recovery_level = min(3, self.recovery_level+1)
        self.reject_count = 0
        if self.recovery_level == 3:
            self.planner.fail(self.target, now)
        action = ('清理全局代价地图，保留局部障碍', '转向开阔处，重新观察后短移',
                  '屏蔽受阻目标并重新选点')[self.recovery_level-1]
        self.transition('RECOVERING', 'clear', self.target, level='recovery', tag='脱困',
                        decision=f'{cause}，触发 L{self.recovery_level} 脱困：{action}')

    def recover(self):
        # Service discovery only on entry to a recovery, outside the 10 Hz control loop.
        if self.state != 'RECOVERING' or self.action:
            return
        pose, now = self.pose(), self.now()
        if not pose or now < self.near_until or self.planner._person_near_robot(pose, now):
            return
        if self.reason == 'clear':
            self.publish_routes()
            # Keep STVL observations of low objects now inside the camera blind zone.
            global_clear = self.clearers[0]
            if global_clear.service_is_ready():
                global_clear.call_async(ClearEntireCostmap.Request())
            self.dwell = now+.5
            if self.recovery_level != 2:
                decision = ('L1 脱困：等待代价地图更新后放宽选点阈值' if self.recovery_level == 1
                            else 'L3 脱困：已屏蔽受阻目标，重新选点')
                self.transition('EXPLORING', 'relaxed', decision=decision, tag='脱困', level='recovery')
                return
        if now-self.scan_time > .5:
            self.transition('RECOVERING', 'wait scan', self.target, decision='等待有效雷达数据，暂停脱困',
                            tag='脱困', level='warn')
            return
        # A clear horizontal scan alone cannot justify a turn over low boxes.
        escape = self.planner.escape_pose(self.grid, self.g, pose)
        if escape is None:
            self.transition('EXPLORING', 'relaxed', decision='未找到可见的脱困落点，重新选点',
                            tag='脱困', level='warn')
        elif abs(remainder(escape[2]-pose[2], 2*pi)) > .35:
            self.send(pose, 'RECOVERING', (*pose[:2], escape[2]), 'escape turn')
        else:
            self.step_out(pose, escape)

    def step_out(self, pose, escape):
        x, y, a = escape
        distance = min(.30, hypot(x-pose[0], y-pose[1]))
        target = pose[0]+distance*cos(a), pose[1]+distance*sin(a), a
        self.send(pose, 'RECOVERING', target, 'escape step')

    def monitor(self, pose, now):
        if self.action.done():
            if self.goal_handle is None:
                self.goal_handle = self.action.result()
                if self.goal_handle.accepted:
                    self.action = self.goal_handle.get_result_async()
                    if self.canceling:
                        self.goal_handle.cancel_goal_async()
                    return
                ok = False
            else:
                ok = not self.canceling and self.action.result().status == GoalStatus.STATUS_SUCCEEDED
        elif self.canceling:
            elapsed = now-self.cancel_time
            if elapsed < (2. if self.state == 'SAVING' else 5.):
                if elapsed >= 3. and self.goal_handle and not self.cancel_retried:
                    self.goal_handle.cancel_goal_async()
                    self.cancel_retried = True
                return
            ok = False
        else:
            if self.state == 'RECOVERING':
                if now-self.scan_time > .5:
                    self.cancel()
                    return
                if pose and self.planner._person_near_robot(pose, now):
                    self.yield_to_person('雷达检测到附近有行人，暂停脱困')
                    return
            if pose:
                if self.translating and hypot(pose[0]-self.sent_pose[0], pose[1]-self.sent_pose[1]) >= .25:
                    self.reset_recovery()
                movement = (hypot(pose[0]-self.last_pose[0], pose[1]-self.last_pose[1])
                            if self.translating else abs(remainder(pose[2]-self.last_pose[2], 2*pi)))
                if movement >= .08:
                    self.last_pose, self.progress = pose, now
                    self.initial_turn = None
                elif self.initial_turn is not None:
                    # Before the first 8 cm, RotationShim can be turning in place.
                    # Count only new net rotation; rocking back cannot buy more time.
                    turn = abs(remainder(pose[2]-self.sent_pose[2], 2*pi))
                    if turn >= self.initial_turn+.08:
                        self.initial_turn, self.progress = turn, now
            if now-self.sent >= self.goal_timeout or now-self.progress >= self.stuck:
                self.cancel()
            return
        self.action = self.goal_handle = None
        self.canceling = False
        if self.state in ('IDLE', 'STARTUP_SWEEP', 'EXPLORING') and self.target is None:
            return  # Previous goal canceled for reset or pedestrian yield.
        if self.state not in ('SAVING', 'STOPPED', 'COMPLETED'):
            self.arrive(pose, now, ok)

    def arrive(self, pose, now, ok):
        moved = hypot(pose[0]-self.sent_pose[0], pose[1]-self.sent_pose[1]) if pose else 0.
        if self.translating and (ok or moved >= .25):
            self.reset_recovery()
        if self.state == 'RECOVERING':
            if (ok and not self.translating and self.recovery_level == 2 and pose
                    and now-self.scan_time <= .5 and now >= self.near_until
                    and not self.planner._person_near_robot(pose, now)):
                escape = self.planner.escape_pose(self.grid, self.g, pose, forward_only=True)
                if escape:
                    self.step_out(pose, escape)
                    return
            self.dwell = now+.45
            self.transition('EXPLORING', 'replan' if ok else 'action failed, replanning',
                            tag='脱困', level='recovery' if ok else 'warn',
                            decision='脱困动作完成，重新选点' if ok else '脱困动作受阻，重新规划')
            return
        if self.state == 'RETURNING':
            self.complete('returned' if ok else 'return blocked')
            return
        if self.state == 'STARTUP_SWEEP':
            if not ok:
                # Humble exposes Spin before activation; retry the same quadrant.
                if now-self.started >= self.goal_timeout:
                    self.transition('STOPPED', 'startup spin blocked')
                else:
                    self.dwell = now+.6
                return
            self.quadrants -= 1
            self.dwell = now+.45
            return
        if self.translating and not ok and pose is None:
            self.reject_count = 0
            self.transition('EXPLORING', 'wait tf', level='warn', tag='定位',
                            decision='位姿缺失或滞后超过 0.4 秒，等待 TF 恢复后重新选点')
            return
        if self.translating and not ok and now-self.sent < 1.5 and moved < .05:
            if not self.reject_count or hypot(pose[0]-self.reject_origin[0], pose[1]-self.reject_origin[1]) >= .10:
                self.reject_origin, self.reject_count = pose, 0
            self.reject_count += 1
            # At L3 a further escalation only restarts the counter and clears
            # the global map again. Let the existing repeated-reject delay apply.
            if self.reject_count >= 2 and self.grid is not None and self.recovery_level < 3:
                self.escalate(f'连续 {self.reject_count} 次导航快速中止，请查看定位和规划日志', now)
                return
            self.planner.deferred.append((*self.target[:2], now+6.))
            self.dwell = now+(2. if self.reject_count >= 3 else .5)
            self.transition('EXPLORING', 'planner rejected, waiting for clearance', level='warn')
            return
        self.reject_count = 0
        if self.translating and not ok and moved < .12 and self.grid is not None:
            self.escalate(f'导航中止或超时，仅移动 {moved:.2f} m', now)
            return
        if self.state == 'GAZING':
            self.planner.record_gaze(self.target, now)
            if ok:
                self.gazes += 1
        elif self.translating:
            if not ok:
                self.planner.fail(self.target, now)
            elif pose:
                self.planner.visits.append(pose[:2])
                if self.reason != 'TRANSIT' and abs(remainder(self.target[2]-pose[2], 2*pi)) > .32:
                    self.transition('ALIGNING', 'face viewpoint', self.target)
                    return
        self.dwell = now+(.45 if ok and now >= self.near_until else 0.)
        self.transition('EXPLORING', 'observing' if ok else 'action failed, replanning')

    def complete(self, reason):
        self.transition('SAVING' if self.auto_save else 'COMPLETED', reason)

    async def wait_for_start(self):
        if self.autostart and (not self.cold_boot_unmapped or all(c.service_is_ready() for c in
                (self.reset_ground, self.reset_fusion, self.reset_slam))):
            await self.start(None, Trigger.Response())
        if self.state != 'STARTUP_SWEEP' or self.action or self.home or self.grid is None:
            return
        pose = self.pose()
        if pose and self.spin.server_is_ready() and self.nav.server_is_ready():
            self.home, self.started = pose, self.now()

    def tick(self):
        now = self.now()
        if (self.home and self.state in ('EXPLORING', 'GAZING', 'ALIGNING', 'RECOVERING') and
                now-self.started >= self.timeout and not self.go_home):
            self.cancel()
            self.complete('time budget')
        if self.action:
            self.monitor(self.pose(), now)
            if self.action or self.state != 'SAVING':
                return
        if self.state == 'SAVING':
            self.store()
            return
        if now < self.near_until:
            return
        if self.state == 'ALIGNING':
            pose = self.pose()
            if pose and not self.planner._person_near_robot(pose, now):
                self.send(pose, 'ALIGNING', self.target, 'face viewpoint')
            return
        if not self.home or self.state not in ('STARTUP_SWEEP', 'EXPLORING'):
            return
        if now < max(self.dwell, self.next_plan) or not (pose := self.pose()):
            return
        if self.quadrants:
            if self.planner._person_near_robot(pose, now):
                return
            # Resume the interrupted quadrant after yielding, not a fresh 90°.
            yaw = self.home[2] + (5-self.quadrants)*pi/2
            self.send(pose, 'STARTUP_SWEEP', (*pose[:2], yaw), 'inspect quadrant')
            return
        expired = now-self.started >= self.timeout
        if not expired:
            self.next_plan = now+.5
            first = self.home[2] if not self.planner.visits and not self.recovery_level else None
            self.plan = self.planner.plan_next_target(
                self.grid, self.g, pose, self.cover.seen, now, departure=first,
                relax_level=min(self.recovery_level, 2),
                at_frontier=self.reason == 'observing' and self.plan.gain_m2 > 0.)
            self.latency.publish(Float64(data=self.plan.plan_ms))
            if self.plan.kind == 'WAIT':
                why = {'near': '近处有疑似行人', 'detour': '绕行路线受阻',
                       'crossing': '穿越通道受阻', 'deferred': '候选目标暂时被屏蔽'}
                self.transition('EXPLORING', 'waiting for clearance',
                                decision=why[self.plan.wait_cause]+'，等待重评')
                return
            if self.plan.kind != 'DONE':
                state = 'GAZING' if self.plan.kind == 'GAZE' else 'EXPLORING'
                self.send(pose, state, self.plan.target, self.plan.kind)
                return
        reason = 'time budget' if expired else 'inspection complete'
        if not expired and self.plan.frontier_count:
            reason = 'no viewpoint'
        u, v = np.rint(self.g.cells(*self.home[:2])).astype(int)
        if self.go_home and self.g.inside(u, v) and 0 <= self.grid[v, u] < 50:
            if not self.planner._person_near_robot(pose, now):
                self.send(pose, 'RETURNING', self.home, reason)
        else:
            self.complete(reason)


def main():
    run(Explorer)


def traffic_main():
    run(TrafficMap)


def run(node_type):
    # Finish the current conversion and any resulting publication before shutdown.
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = node_type()
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    try:
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=.1)
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
