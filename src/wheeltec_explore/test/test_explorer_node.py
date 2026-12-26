from concurrent.futures import Future
from unittest.mock import Mock

from nav_msgs.msg import OccupancyGrid
from nav2_msgs.srv import SaveMap
import numpy as np
import pytest
from slam_toolbox.srv import SerializePoseGraph

from wheeltec_explore.explorer_node import Explorer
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
    n.translating, n.sent = True, 0.
    n.near_until = n.dwell = 0.
    n.planner = Planner()
    n.reject_count = 0
    return n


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
