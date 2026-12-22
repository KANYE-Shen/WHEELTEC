"""Stage 1 exploration. Nav2 owns every motion, including in-place inspection."""
import json
from math import atan2, cos, hypot, pi, remainder, sin

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import SaveMap
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from .esdf_planner import AstraCoverage, FOV, Geometry, Planner, STOP_CLEARANCE, pedestrian_centres


def yaw(q):
    return atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Explorer(Node):
    def __init__(self):
        super().__init__('explorer_node')
        param = lambda name, value: self.declare_parameter(name, value).value
        self.options = {k: param(k, v) for k, v in dict(
            safe_clearance_m=.22, min_frontier_cells=4, min_uncovered_cells=12,
            target_astra_coverage=.85, gaze_enabled=True, gaze_cooldown_s=60.,
            gaze_min_range_m=.75, gaze_max_range_m=2.4).items()}
        self.timeout = param('explore_timeout_s', 220.)
        self.goal_timeout = param('goal_timeout_s', 30.)
        self.stuck = param('no_progress_timeout_s', 12.)
        self.auto_save = param('auto_save', True)
        self.go_home = param('return_to_start', False)
        self.prefix = param('map_save_prefix', '/tmp/wheeltec_map')
        self.saver = self.create_client(SaveMap, param('map_saver_service', '/map_saver_server/save_map'))
        self.graph = self.create_client(SerializePoseGraph, param('serialize_service', '/slam_toolbox/serialize_pose_graph'))
        # Let Nav2 replan at 1 Hz. Leave failed goals to the explorer instead
        # of backing into low obstacles outside the camera's field of view.
        self.nav_tree = (get_package_share_directory('nav2_bt_navigator') +
                         '/behavior_trees/navigate_w_replanning_time.xml')
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.spin = ActionClient(self, Spin, '/spin')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.status = self.create_publisher(String, '/explore/status', 10)
        self.cone = self.create_publisher(Marker, '/explore/gaze_cone', 5)
        self.latency = self.create_publisher(Float64, '/explore/plan_ms', 10)
        self.routes = self.create_publisher(OccupancyGrid, '/explore/navigation_map',
                                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, '/fusion/floor_ranges', self.floor, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/fusion/static_points', self.cloud, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(String, '/perception/person_boxes', self.people, 5)
        self.create_service(Trigger, '/explore/start', self.start)
        self.create_service(Trigger, '/explore/stop', self.stop)
        self.create_service(Trigger, '/explore/save_map', self.save)
        self.state, self.reason, self.saved = 'IDLE', '', ''
        self.grid = self.target = self.plan = self.home = None
        self.cover = AstraCoverage()
        self.action = self.goal_handle = self.saving = None
        self.canceling = False
        self.near_until = self.dwell = self.next_plan = self.gazes = 0
        self.create_timer(.5, self.report)
        self.create_timer(.5, self.wait_for_start)
        self.create_timer(.1, self.tick)
        if param('autostart', False):
            self.start(None, Trigger.Response())

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, yaw(t.rotation)

    def on_map(self, msg):
        m = msg.info
        p = m.origin.position
        self.grid = np.frombuffer(msg.data, np.int8).reshape(m.height, m.width)
        self.g = Geometry(self.grid.shape, m.resolution, (p.x, p.y, yaw(m.origin.orientation)))
        self.cover.align(self.g)
        # Preserve the fused source for scoring, inspection and both save services.
        if self.home:
            traffic = self.planner.traffic(self.g, self.now())
            if traffic is not None:
                self.grid = self.grid.copy()
                routes = np.frombuffer(msg.data, np.int8).reshape(self.g.shape)
                # Taper the shoulder so a detour does not hug the next obstacle.
                lane = (traffic < STOP_CLEARANCE) & (routes >= 0) & (routes < 50)
                cost = np.minimum(80, (STOP_CLEARANCE-traffic[lane])*350).astype(np.int8)
                routes[lane] = np.maximum(routes[lane], cost)
        self.routes.publish(msg)

    def floor(self, msg):
        if self.grid is not None and (pose := self.pose()):
            self.cover.update(pose, msg.ranges)

    def cloud(self, msg):
        if self.grid is not None and msg.width and (pose := self.pose()):
            xy = np.ndarray((msg.width, 2), dtype='<f4', buffer=msg.data, strides=(msg.point_step, 4))
            self.cover.mark(pose, xy)

    def scan(self, msg):
        if self.home and (pose := self.pose()):
            ranges = np.frombuffer(msg.ranges, np.float32)
            angles = msg.angle_min+msg.angle_increment*np.arange(ranges.size)
            self.planner.scan_edges(pose, ranges, angles)
            self.planner.track(pose, pedestrian_centres(ranges, angles), self.now())

    def people(self, msg):
        if any(b['depth_m'] < 1.3 for b in json.loads(msg.data)['boxes']):
            self.near_until = self.now()+.7

    def report(self):
        data = dict(state=self.state, reason=self.reason, target=self.target,
                    gaze_count=self.gazes, saved_prefix=self.saved)
        for key in ('coverage_ratio', 'astra_coverage_ratio', 'frontier_count', 'uncovered_count', 'plan_ms'):
            data[key] = getattr(self.plan, key, 0)
        self.status.publish(String(data=json.dumps(data)))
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

    def transition(self, state, reason='', target=None):
        self.state, self.reason, self.target = state, reason, target
        self.report()

    def start(self, _, response):
        if self.state in ('IDLE', 'COMPLETED', 'STOPPED') and not self.action:
            self.planner = Planner(**self.options)
            self.home = self.plan = None
            self.saved = ''
            self.gazes = self.dwell = self.next_plan = 0
            self.reject_count = 0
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

    def stop(self, _, response):
        self.cancel()
        self.saving = None
        self.transition('STOPPED', 'operator stop')
        response.success = True
        return response

    def save(self, _, response):
        if self.grid is not None and not self.saving:
            self.cancel()
            self.transition('SAVING', 'operator save')
            response.success = True
        response.message = self.state
        return response

    def store(self):
        if not self.saving:
            req = SaveMap.Request(map_topic='/map', map_url=self.prefix, image_format='pgm',
                                  map_mode='trinary', free_thresh=.25, occupied_thresh=.65)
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
        self.translating = state in ('EXPLORING', 'RETURNING')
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
            goal.target_yaw = remainder(target[2]-pose[2], 2*pi)
            goal.time_allowance = Duration(seconds=self.goal_timeout).to_msg()
        self.sent_pose = self.last_pose = pose
        self.progress = self.sent = self.now()
        self.action = client.send_goal_async(goal)
        self.transition(state, reason, target)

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
            if pose:
                movement = (hypot(pose[0]-self.last_pose[0], pose[1]-self.last_pose[1])
                            if self.translating else abs(remainder(pose[2]-self.last_pose[2], 2*pi)))
                if movement >= .08:
                    self.last_pose, self.progress = pose, now
            if now-self.sent >= self.goal_timeout or now-self.progress >= self.stuck:
                self.cancel()
            return
        self.action = self.goal_handle = None
        self.canceling = False
        if self.state not in ('SAVING', 'STOPPED', 'COMPLETED'):
            self.arrive(pose, now, ok)

    def arrive(self, pose, now, ok):
        if self.state == 'RETURNING':
            self.complete('returned' if ok else 'return blocked')
            return
        if self.state == 'STARTUP_SWEEP':
            if not ok:
                # Humble exposes the action before lifecycle activation. Stay
                # stationary and retry the same quadrant on rejection or abort.
                if now-self.started >= self.goal_timeout:
                    self.transition('STOPPED', 'startup spin blocked')
                else:
                    self.dwell = now+.6
                return
            self.quadrants -= 1
            self.dwell = now+.45
            return
        # A stationary, immediate rejection can originate at the start cell.
        # Cool the target briefly without counting it as an unreachable goal.
        if (self.translating and not ok and pose and now-self.sent < 1.5 and
                hypot(pose[0]-self.sent_pose[0], pose[1]-self.sent_pose[1]) < .05):
            if not self.reject_count or hypot(pose[0]-self.reject_origin[0], pose[1]-self.reject_origin[1]) >= .10:
                self.reject_origin, self.reject_count = pose, 0
            self.reject_count += 1
            self.planner.deferred.append((*self.target[:2], now+6.))
            self.dwell = now+(2. if self.reject_count >= 3 else .5)
            self.transition('EXPLORING', 'planner rejected, waiting for clearance')
            return
        self.reject_count = 0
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

    def wait_for_start(self):
        if self.state != 'STARTUP_SWEEP' or self.home or self.grid is None:
            return
        pose = self.pose()
        if pose and self.spin.server_is_ready() and self.nav.server_is_ready():
            self.home, self.started = pose, self.now()

    def tick(self):
        now = self.now()
        if (self.home and self.state in ('EXPLORING', 'GAZING', 'ALIGNING') and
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
        if self.state == 'ALIGNING':
            pose = self.pose()
            if pose and not self.planner._person_near_robot(pose, now):
                self.send(pose, 'ALIGNING', self.target, 'face viewpoint')
            return
        if self.state not in ('STARTUP_SWEEP', 'EXPLORING') or now < max(self.dwell, self.next_plan):
            return
        if not self.home:
            return
        pose = self.pose()
        if not pose:
            return
        if self.quadrants:
            if self.planner._person_near_robot(pose, now):
                return
            self.send(pose, 'STARTUP_SWEEP', (*pose[:2], pose[2]+pi/2), 'inspect quadrant')
            return
        expired = now-self.started >= self.timeout
        if not expired:
            self.next_plan = now+.5
            first = self.home[2] if not self.planner.visits else None
            self.plan = self.planner.plan_next_target(self.grid, self.g, pose, self.cover.seen, now,
                                                      first, now < self.near_until)
            self.latency.publish(Float64(data=self.plan.plan_ms))
            if self.plan.kind == 'WAIT':
                self.transition('EXPLORING', 'waiting for clearance')
                return
            if self.plan.kind != 'DONE':
                state = 'GAZING' if self.plan.kind == 'GAZE' else 'EXPLORING'
                self.send(pose, state, self.plan.target, self.plan.kind)
                return
        reason = 'time budget' if expired else 'inspection complete'
        u, v = np.rint(self.g.cells(*self.home[:2])).astype(int)
        if self.go_home and self.g.inside(u, v) and 0 <= self.grid[v, u] < 50:
            if not self.planner._person_near_robot(pose, now):
                self.send(pose, 'RETURNING', self.home, reason)
        else:
            self.complete(reason)


def main():
    rclpy.init()
    node = Explorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
