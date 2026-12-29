import json
from concurrent.futures import Future
from unittest.mock import Mock

from nav_msgs.msg import OccupancyGrid
from nav2_msgs.srv import SaveMap
import numpy as np
import pytest
from slam_toolbox.srv import SerializePoseGraph

from wheeltec_explore.explorer_node import Explorer, TrafficMap
from wheeltec_explore.esdf_planner import Planner


POSE = (0., 0., 0.)


@pytest.fixture
def node():
    n = Explorer.__new__(Explorer)
    n.now = Mock(return_value=10.)
    n.report = Mock()
    n.pose = Mock(return_value=POSE)
    n.home = n.last_pose = n.sent_pose = POSE
    n.started = 0.
    n.timeout = 170.
    n.auto_save, n.go_home = True, False
    n.action, n.goal_handle = Future(), Mock()
    n.canceling = False
    n.state, n.target = 'EXPLORING', (1., 0., 0.)
    n.translating, n.sent, n.initial_turn = True, 0., 0.
    n.near_until = n.dwell = 0.
    n.planner = Planner()
    n.reject_count = 0
    return n


def test_report_ties_a_path_to_the_current_translation_only(node):
    node.event = node.plan = None
    node.reason, node.last_decision_zh, node.saved = 'TRANSIT', '', ''
    node.options = {'safe_clearance_m': .22}
    node.gazes, node.sent = 0, 8.75
    node.pose.return_value = None
    node.status = Mock()

    def start_stamp():
        Explorer.report(node)
        return json.loads(node.status.publish.call_args.args[0].data)['nav_started']

    assert start_stamp() == 8.75
    node.translating = False
    assert start_stamp() is None
    node.translating = True
    node.cancel()
    assert start_stamp() is None
    node.action, node.canceling = None, False
    assert start_stamp() is None


@pytest.mark.parametrize('kind,gain,inspect', [
    ('FRONTIER', 1., True), ('TRANSIT', 1., True), ('TRANSIT', 0., False),
    ('COVERAGE', 0., False), ('GAZE', 0., False)])
def test_only_arrival_on_a_survey_leg_offers_a_depth_look(node, kind, gain, inspect):
    node.action, node.quadrants, node.next_plan = None, 0, 0.
    node.reason, node.plan = 'observing', Mock(kind=kind, gain_m2=gain)
    node.g, node.cover, node.latency, node.send = Mock(), Mock(), Mock(), Mock()
    node.planner.plan_next_target = Mock(return_value=Mock(kind='FRONTIER', plan_ms=1.))
    node.tick()
    assert node.planner.plan_next_target.call_args.kwargs['at_frontier'] is inspect


def test_navigation_counts_initial_turn_not_oscillation_or_wheel_stall(node):
    node.stuck, node.goal_timeout, node.progress = 8., 30., 0.
    node.sent_pose = node.last_pose = (0., 0., 3.)
    # Like a RotationShim turn crossing pi, no translation yet.
    node.monitor((.02, 0., -2.8), 4.)
    node.monitor((.04, 0., -2.2), 8.)
    assert not node.canceling and node.progress == 8.
    node.monitor((.02, 0., -2.8), 12.)
    node.monitor((.04, 0., -2.2), 16.)
    assert node.canceling


def test_navigation_requires_displacement_after_startup_turn(node):
    node.stuck, node.goal_timeout, node.progress = 8., 30., 0.
    node.monitor((.05, 0., .5), 2.)
    node.monitor((.09, 0., .6), 4.)
    assert node.progress == 4.  # Translation accumulates independently of yaw.
    node.monitor((.09, 0., 1.5), 12.)
    assert node.canceling


def test_dropped_cancel_retries_once_and_releases(node):
    handle = node.goal_handle
    node.cancel()
    for t in (12.9, 13., 13.1, 14.9):
        node.monitor(POSE, t)
        assert handle.cancel_goal_async.call_count == (1 if t < 13 else 2)
        assert node.action is not None
    node.monitor(POSE, 15.)
    assert node.action is node.goal_handle is None and not node.canceling
    assert node.state == 'EXPLORING' and len(node.planner.failures) == 1


@pytest.mark.parametrize('accepted', [True, False])
def test_budget_saves_both_artifacts_despite_missing_action_result(node, accepted):
    if not accepted:
        node.goal_handle = None
    node.saving, node.prefix = None, '/tmp/test_stage1'
    node.saver, node.graph = Mock(), Mock()
    node.saver.call_async.return_value = image = Future()
    node.graph.call_async.return_value = graph = Future()
    node.now.return_value = 170.
    node.tick()
    assert node.state == 'SAVING'
    node.now.return_value = 172.
    node.tick()
    assert node.action is node.goal_handle is None and not node.canceling
    node.saver.call_async.assert_called_once()
    node.graph.call_async.assert_called_once()
    image.set_result(SaveMap.Response(result=True))
    graph.set_result(SerializePoseGraph.Response(result=SerializePoseGraph.Response.RESULT_SUCCESS))
    node.tick()
    assert node.state == 'COMPLETED' and node.saved == node.prefix
    assert node.reason == 'time budget'
    assert '时间已到' in node.last_decision_zh and node.prefix in node.last_decision_zh
    assert not node.planner.failures


def test_fast_rejects_pause_without_exhausting_targets(node):
    for i in range(6):
        node.sent = i * 3.
        node.target = (1., i*.6, 0.)
        node.arrive((.01, 0., 0.), node.sent+.2, False)
        if i >= 2:
            assert node.dwell >= node.sent+2.2
    assert not node.planner.failures
    node.target = (1., 0., 0.)
    node.arrive((.06, 0., 0.), node.sent+.3, False)
    assert len(node.planner.failures) == 1 and node.reject_count == 0


def test_fast_rejects_at_l3_use_existing_backoff_instead_of_clearing_again(node):
    node.grid = np.zeros((1, 1), np.int8)
    node.recovery_level = 3
    node.publish_routes = Mock()
    for i in range(3):
        node.sent, node.target = i*1., (1., .6*i, 0.)
        node.arrive(POSE, node.sent+.2, False)
        assert node.state == 'EXPLORING'
    assert node.dwell == pytest.approx(4.2)
    assert len(node.planner.deferred) == 3
    node.target, node.reason = (.3, 0., 0.), 'TRANSIT'
    node.arrive(node.target, 6., True)
    assert not node.recovery_level and not node.reject_count


def test_navigation_overlay_preserves_fused_obstacles_and_unknown(node):
    msg = OccupancyGrid()
    msg.info.width, msg.info.height, msg.info.resolution = 6, 1, .05
    msg.data = [-1, 0, 100, 0, 0, 0]
    node.cover, node.routes = Mock(), Mock()
    node.planner.traffic = Mock(return_value=np.array([[0., 0., 0., 1., .55, .62]]))
    node.on_map(msg)
    np.testing.assert_array_equal(node.grid, [[-1, 0, 100, 0, 0, 0]])
    data = node.routes.publish.call_args.args[0].data
    assert 65 <= data[1] <= 80 and (data[0], data[2], data[3]) == (-1, 100, 0)
    assert tuple(data[4:]) == (24, 0)


def test_recovery_relaxes_only_the_temporary_traffic_penalty(node):
    msg = OccupancyGrid()
    msg.info.width, msg.info.height, msg.info.resolution = 10, 1, .05
    msg.data = [-1, 100, 65, 0, 32, -1, 100, 0, 0, 0]
    original = list(msg.data)
    node.cover, node.routes = Mock(), Mock()
    node.planner.traffic = Mock(return_value=np.zeros((1, 10)))
    node.recovery_level = 2
    node.on_map(msg)
    data = node.routes.publish.call_args.args[0].data
    assert list(data[:7]) == original[:7]
    assert data[9] > 0
    assert list(msg.data) == original
    node.planner.traffic.return_value = None
    node.publish_routes()
    assert list(node.routes.publish.call_args.args[0].data) == original


def test_arrival_defers_alignment_until_person_clears(node):
    node.action = node.goal_handle = None
    node.target = target = (0., 0., 1.)
    node.reason = 'COVERAGE'
    node.planner.pedestrians[(.4, 0.)] = 10.
    node.send = Mock()
    node.arrive(POSE, 10., True)
    node.send.assert_not_called()
    node.tick()
    node.send.assert_not_called()
    node.now.return_value = 11.
    node.tick()
    node.send.assert_called_once_with(POSE, 'ALIGNING', target, 'face viewpoint')


def test_stale_map_pose_is_not_a_physical_blockage(node):
    from geometry_msgs.msg import TransformStamped
    tf = TransformStamped()
    tf.header.stamp.sec = 9
    tf.header.stamp.nanosec = 500000000
    tf.transform.rotation.w = 1.
    node.tf = Mock()
    node.tf.lookup_transform.return_value = tf
    node.grid = np.zeros((1, 1), np.int8)
    assert Explorer.pose(node) is None  # now=10 s, transform is 500 ms old
    node.arrive(None, 10., False)
    assert node.reason == 'wait tf' and node.recovery_level == 0
    assert not node.planner.failures and not node.planner.deferred
    tf.header.stamp.nanosec = 950000000
    assert Explorer.pose(node) == POSE


def test_interrupted_startup_finishes_the_same_quadrant(node):
    node.action = node.goal_handle = None
    node.quadrants, node.next_plan = 4, 0.
    node.home = (0., 0., 2.5)
    # Already turned 60 degrees before yielding; yaw has wrapped past pi.
    node.pose.return_value = (0., 0., 2.5 + np.pi/3 - 2*np.pi)
    node.spin = Mock()
    node.goal_timeout = 30.
    node.tick()
    goal = node.spin.send_goal_async.call_args.args[0]
    assert goal.target_yaw == pytest.approx(np.pi/6)


def test_recovery_keeps_local_obstacles_and_turns_instead_of_blind_backup(node):
    node.action = None
    node.state, node.reason, node.recovery_level = 'RECOVERING', 'clear', 2
    node.publish_routes = Mock()
    node.clearers = [Mock(), Mock()]
    node.scan_time = 10.
    node.scan_angles, node.scan_ranges = np.array([2.8]), np.array([2.])
    node.backup, node.send = Mock(), Mock()
    node.grid, node.g = Mock(), Mock()
    node.planner.escape_pose = Mock(return_value=(0., .8, np.pi/2))
    node.recover()
    node.clearers[0].call_async.assert_called_once()
    node.clearers[1].call_async.assert_not_called()
    node.send.assert_called_once_with(POSE, 'RECOVERING', (0., 0., np.pi/2), 'escape turn')


def test_escalation_preserves_previous_six_second_deferral(node):
    node.grid = np.zeros((1, 1), np.int8)
    node.recovery_level = 2
    node.sent, node.target = 204.1, (1.99, -3.38, 1.8)
    node.arrive(POSE, 205.1, False)
    node.sent, node.target = 205.6, (2.44, -3.18, 1.87)
    node.arrive(POSE, 205.9, False)
    assert node.recovery_level == 3
    assert node.planner.deferred == [(1.99, -3.38, 211.1)]
    assert node.planner.failures == [(2.44, -3.18, 295.9)]


@pytest.mark.parametrize('level', [2, 3])
def test_recovery_does_not_retry_a_lidar_only_spin_by_a_low_box(node, level):
    # A long open laser arc can lie above a box. L2 has no visible stop;
    # after L2 fails, L3 should exclude the goal rather than spin again.
    node.action, node.scan_time = None, 10.
    node.state, node.reason, node.recovery_level = 'RECOVERING', 'clear', level
    node.publish_routes, node.clearers, node.send = Mock(), [Mock(), Mock()], Mock()
    node.scan_angles, node.scan_ranges = np.array([2.8]), np.array([2.])
    node.grid, node.g = Mock(), Mock()
    node.planner.escape_pose = Mock(return_value=None)
    node.recover()
    node.send.assert_not_called()
    assert node.state == 'EXPLORING' and node.target is None
    if level == 3:
        node.planner.escape_pose.assert_not_called()


@pytest.mark.parametrize('state,visited,delay', [
    ('EXPLORING', True, True), ('EXPLORING', False, False),
    ('GAZING', True, False), ('ALIGNING', True, False), ('STARTUP_SWEEP', False, False),
])
def test_yield_defers_a_survey_stop_not_the_initial_departure_or_a_turn(node, state, visited, delay):
    node.state, node.reason, node.stuck = state, 'COVERAGE', 8.
    if visited:
        node.planner.visits.append(POSE[:2])
    node.yield_to_person('行人')
    node.yield_to_person('行人')
    assert node.canceling and node.reason == 'pedestrian' and node.target is None
    assert node.planner.deferred == ([(1., 0., 18.)] if delay else [])
    assert not node.planner.failures


def test_pedestrian_at_departure_does_not_blacklist_a_distant_opening(node):
    node.reason, node.target, node.stuck = 'FRONTIER', (4.48, -3.17, 1.), 8.
    node.planner.visits.append((-.42, -1.51))
    node.last_pose = (-.42, -1.51, -.4)
    node.yield_to_person('行人')
    assert node.canceling and not node.planner.deferred
    node.reason, node.target = 'FRONTIER', (4.48, -3.17, 1.)
    node.last_pose = (4., -3., 0.)
    node.yield_to_person('行人')
    assert node.planner.deferred == [(4.48, -3.17, 18.)]


def test_interrupted_inspection_enters_cooldown_but_does_not_count(node):
    node.state, node.reason, node.gazes = 'GAZING', 'GAZE', 0
    node.translating = False
    point = node.target[:2]
    node.yield_to_person('行人')
    assert node.planner.gazes[point] == node.now()+node.planner.cooldown
    assert node.gazes == 0 and node.canceling


def test_localization_refreshes_routes_without_new_static_maps():
    from wheeltec_explore.explorer_node import TrafficMap

    node = TrafficMap.__new__(TrafficMap)
    node.planner, node.routes = Planner(), Mock()
    node.now = Mock(return_value=10.)
    node.planner.track(POSE, [(1., y) for y in np.arange(-.5, .51, .1)], 10.)
    node.refresh()
    node.routes.publish.assert_not_called()
    msg = OccupancyGrid()
    msg.info.width, msg.info.height, msg.info.resolution = 48, 20, .05
    msg.data = [-1, 100] + [0]*958
    node.on_map(msg)
    costs = node.routes.publish.call_args.args[0].data
    assert list(costs[:2]) == [-1, 100] and 0 < costs[20] < 100
    assert msg.data[20] == 0
    node.now.return_value = 111.
    node.refresh()
    assert node.routes.publish.call_args.args[0].data == msg.data
    node.refresh()
    assert node.routes.publish.call_count == 2


@pytest.mark.parametrize('ok,reason', [(True, 'replan'), (False, 'action failed, replanning')])
def test_escape_step_reports_failure_for_flight_recorder(node, ok, reason):
    node.state, node.reason = 'RECOVERING', 'escape step'
    node.arrive(POSE, 10., ok)
    assert node.state == 'EXPLORING' and node.reason == reason


def test_person_before_l2_starts_delays_clear_instead_of_skipping_recovery(node):
    # A person was reported 20 ms after the transition to L2, before recover() ran.
    node.action, node.scan_time = None, 10.
    node.state, node.reason, node.recovery_level = 'RECOVERING', 'clear', 2
    node.publish_routes, node.clearers, node.send = Mock(), [Mock(), Mock()], Mock()
    node.grid, node.g = Mock(), Mock()
    node.planner.escape_pose = Mock(return_value=(.8, 0., 0.))
    person = Mock(data='{"boxes":[{"depth_m":1.0}]}')
    node.people(person)
    node.recover()
    node.send.assert_not_called()
    node.clearers[0].call_async.assert_not_called()
    assert (node.state, node.reason) == ('RECOVERING', 'clear')
    node.now.return_value = node.scan_time = 11.
    node.recover()
    node.clearers[0].call_async.assert_called_once()
    node.send.assert_called_once_with(POSE, 'RECOVERING', (.3, 0., 0.), 'escape step')
    # A detection during actual motion must still cancel it.
    node.action, node.reason = Future(), 'escape step'
    node.people(person)
    assert node.canceling and node.reason == 'pedestrian'


@pytest.mark.parametrize('direction', [-1., 1.])
def test_swept_route_cost_follows_current_motion_not_shuttle_history(node, direction):
    # Same present position and lane in both cases. Only the last 0.5 s differs.
    msg = OccupancyGrid()
    msg.info.width, msg.info.height, msg.info.resolution = 101, 21, .05
    msg.info.origin.position.x, msg.info.origin.position.y = -2.525, -.525
    msg.info.origin.orientation.w = 1.
    msg.data = [0] * (101 * 21)
    for col, value in [(45, -1), (55, 100), (56, 65)]:
        msg.data[10*101+col] = value
    node.cover, node.routes = Mock(), Mock()
    node.planner.pedestrians = {(i/10, 0.): 5. for i in range(-12, 13)}
    node.planner.pedestrians[-direction*.4, 0.] = 9.5
    node.planner.pedestrians[0., 0.] = 10.
    original = list(msg.data)
    node.on_map(msg)

    def row():
        return list(node.routes.publish.call_args.args[0].data)[1010:1111]

    ahead, behind = (70, 30) if direction > 0 else (30, 70)
    assert row()[behind] == 80 < row()[ahead] < 100
    assert [row()[i] for i in (45, 55, 56)] == [-1, 100, 65]
    assert list(msg.data) == original
    node.now.return_value = 10.5
    node.publish_routes()
    assert row()[ahead] == row()[behind] == 80


def test_cold_reload_only_yields_inside_the_live_body_not_its_detour_band():
    n = TrafficMap.__new__(TrafficMap)
    n.now, n.routes, n.planner = Mock(return_value=10.), Mock(), Planner()
    n.planner.pedestrians = {(i/10, 0.): 5. for i in range(-12, 13)}
    n.planner.pedestrians[-.4, 0.] = 9.5
    n.planner.pedestrians[0., 0.] = 10.
    msg = OccupancyGrid()
    msg.info.width, msg.info.height, msg.info.resolution = 101, 21, .05
    msg.info.origin.position.x, msg.info.origin.position.y = -2.525, -.525
    msg.info.origin.orientation.w = 1.
    msg.data = [0] * (101 * 21)
    msg.data[10*101+65], msg.data[10*101+66] = -1, 100
    n.on_map(msg)

    def field():
        return np.asarray(n.routes.publish.call_args.args[0].data).reshape(21, 101)

    assert list(field()[10, 65:67]) == [-1, 100]
    assert field()[10, 30] == 80  # Same lane, walking away.
    assert field()[14, 60] == 99 and field()[16, 60] == 98  # 20 vs 30 cm to sweep.
    # A person 1 m upstream at 0.8 m/s influences the route, but should
    # not trap a robot that is already leaving the crossing.
    assert field()[10, 70] == 98
    n.now.return_value = 10.5
    n.refresh()
    assert field()[14, 70] == 80
    n.now.return_value = 111.
    n.refresh()
    np.testing.assert_array_equal(field().ravel(), msg.data)


def test_scan_keeps_measurement_time_for_live_clearance(node):
    from sensor_msgs.msg import LaserScan
    scan = LaserScan()
    scan.header.stamp.sec = 8
    scan.header.stamp.nanosec = 500000000
    scan.range_min, scan.range_max = .16, 12.
    scan.angle_increment = .08
    scan.ranges = [.6, .54, .52, .50, .52, .54, .6]
    node.scan(scan)
    assert node.scan_time == 8.5
    assert node.planner.pedestrians
    assert not node.planner._person_near_robot(POSE, node.now())
