from math import hypot, pi
from time import perf_counter

import numpy as np
import pytest

from wheeltec_explore.esdf_planner import (
    AstraCoverage, Geometry, Planner, components, reachability)


G = Geometry((200, 200), .05, (-5.025, -5.025, 0.))
POSE = (0., 0., 0.)


def test_esdf_and_disconnected_room():
    grid = np.zeros(G.shape, np.int8)
    grid[:, 105] = 100
    grid[70] = -1
    esdf, reachable = reachability(grid, G, POSE, .22)
    assert esdf[100, 100] == pytest.approx(.25)
    assert reachable[100, 100] and not reachable[100, 101]
    assert not reachable[:, 106:].any() and not reachable[:71].any()
    # Localization in inflation buffer, then beyond maximum snap distance.
    assert reachability(grid, G, (.1, 0., 0.), .22)[1][100, 100]
    grid[80:120, 80:120] = -1
    assert not reachability(grid, G, POSE, .22)[1].any()


def test_frontier_standoff_and_blacklist():
    grid = np.zeros(G.shape, np.int8)
    grid[:, 160:] = -1
    p = Planner()
    seen = np.ones_like(grid, np.uint8)
    plan = p.plan_next_target(grid, G, POSE, seen, 0.)
    assert plan.kind == 'FRONTIER' and plan.frontier_count == 1
    assert (plan.clearance_m, plan.stop_m) == (.22, .32)
    x, y, yaw = plan.target
    assert .65 <= hypot(x-2.95, y+.025) <= 1.8
    assert abs(yaw) < .1
    p.fail(plan.target, 0.)
    assert hypot(*(np.subtract(p.plan_next_target(grid, G, POSE, seen, 1.).target[:2], (x, y)))) >= .45
    assert p.plan_next_target(grid, G, POSE, seen, 91.).target == plan.target
    p.fail(plan.target, 92.)
    assert p.plan_next_target(grid, G, POSE, seen, 200.).target != plan.target
    mask = np.eye(3, dtype=np.uint8)
    assert len(components(mask, 4)) == 0 and len(components(mask, 3)) == 1


def test_gain_counts_unique_unknown_area_and_stops_at_a_wall():
    from wheeltec_explore.esdf_planner import frontier_gain
    grid = np.zeros(G.shape, np.int8)
    grid[97:104, 120:130] = -1
    grid[97:104, 60:70] = -1  # Behind the observation direction.
    assert frontier_gain(grid, G, 100, 100, 0.) == pytest.approx(70*G.res**2)
    grid[:, 125] = 100
    assert frontier_gain(grid, G, 100, 100, 0.) == pytest.approx(35*G.res**2)
    assert frontier_gain(grid, G, 1, 100, pi) == 0.


def test_large_opening_beats_a_near_long_slit_and_local_gaze():
    grid = np.zeros(G.shape, np.int8)
    grid[70:131, 72:74] = -1  # 0.305 m², long perimeter near the robot.
    grid[72:129, 166:] = -1   # 4.845 m², shorter perimeter beyond the open floor.
    seen = np.ones_like(grid, np.uint8)
    p = Planner()
    plan = p.plan_next_target(grid, G, POSE, seen, 0.)
    assert plan.kind == 'FRONTIER' and plan.target[0] > 1.
    assert plan.gain_m2 > 1.
    u, v = np.rint(G.cells(*plan.target[:2])).astype(int)
    assert grid[v, u] == 0

    seen.fill(0)
    grid[130, 100] = 100
    assert p.plan_next_target(grid, G, POSE, seen, 1.).kind == 'FRONTIER'
    grid[:, 140] = 100  # The large opening no longer has a reachable viewpoint.
    assert p.plan_next_target(grid, G, POSE, seen, 2.).kind == 'GAZE'
    seen.fill(1)
    assert p.plan_next_target(grid, G, POSE, seen, 3.).target[0] < 0.


def test_opening_across_old_lane_beats_local_slit_but_not_a_live_person():
    grid = np.zeros(G.shape, np.int8)
    grid[70:131, 72:74] = -1
    grid[:, 180:] = -1
    seen = np.ones_like(grid, np.uint8)
    p = Planner()
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-125)*G.res, g.shape)
    plan = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert plan.kind == 'TRANSIT' and plan.target[0] > 0
    p.pedestrians = {(1.25, 0.): 2.}
    local = p.plan_next_target(grid, G, POSE, seen, 2.)
    assert local.kind == 'FRONTIER' and local.target[0] < 0.
    assert p.plan_next_target(grid, G, POSE, seen, 3.).target == plan.target
    p.pedestrians = {(.8, 0.): 4.}
    assert p.plan_next_target(grid, G, POSE, seen, 4.).wait_cause == 'near'


def test_sweep_an_open_side_before_staging_for_another_large_region():
    grid = np.zeros(G.shape, np.int8)
    grid[:, :6] = grid[:, 180:] = -1
    seen = np.ones_like(grid, np.uint8)
    p = Planner()
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-125)*G.res, g.shape)
    first = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert first.kind == 'FRONTIER' and first.target[0] < 0.
    # Once only the narrow edge remains, do not spend a trip on it first.
    grid[:, 4:6] = 0
    assert p.plan_next_target(grid, G, POSE, seen, 2.).kind == 'TRANSIT'
    grid[:, :4] = 0
    assert p.plan_next_target(grid, G, POSE, seen, 3.).kind == 'TRANSIT'


def test_substantially_larger_opening_beats_the_cost_of_both_curbs():
    grid = np.zeros(G.shape, np.int8)
    grid[:, :6] = grid[:, 155:] = -1
    seen = np.ones_like(grid, np.uint8)
    p = Planner()
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-121)*G.res, g.shape)
    plan = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert plan.kind == 'TRANSIT' and plan.gain_m2 > 1.6
    p.pedestrians = {(1.05, 0.): 2.}
    assert p.plan_next_target(grid, G, POSE, seen, 2.).target[0] < 0.


def test_no_long_detour_for_a_slit_while_yielding_to_a_pedestrian():
    grid = np.zeros(G.shape, np.int8)
    grid[:, :4] = grid[:, 180:] = -1
    grid[60:141, 55] = 100  # The hairline strip requires going round a wall.
    seen = np.ones_like(grid, np.uint8)
    p = Planner()
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-125)*G.res, g.shape)
    p.pedestrians = {(1.25, 0.): 1.}
    assert p.plan_next_target(grid, G, POSE, seen, 1.).wait_cause == 'crossing'
    assert p.plan_next_target(grid, G, POSE, seen, 2.).kind == 'TRANSIT'
    grid[:, 180:] = 0
    assert p.plan_next_target(grid, G, POSE, seen, 3.).kind == 'FRONTIER'


def test_busy_crossing_does_not_suppress_a_large_opening_around_a_wall():
    grid = np.zeros(G.shape, np.int8)
    grid[:, :10] = grid[:, 155:] = -1
    grid[60:141, 55] = 100  # The left view needs a detour, not a crossing.
    grid[78, 153] = grid[121, 153] = 100
    seen = np.ones_like(grid, np.uint8)
    p = Planner()
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-121)*G.res, g.shape)
    p.pedestrians = {(1.05, 0.): 1.}
    here = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert here.kind == 'FRONTIER' and here.target[0] < 0
    assert p.plan_next_target(grid, G, POSE, seen, 2.).kind == 'TRANSIT'


def test_gaze_while_the_only_large_opening_is_blocked():
    grid = np.zeros(G.shape, np.int8)
    grid[:, 180:] = -1
    grid[130, 100] = 100
    seen = np.zeros_like(grid, np.uint8)
    p = Planner()
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-125)*G.res, g.shape)
    p.pedestrians = {(1.25, 0.): 1.}
    assert p.plan_next_target(grid, G, POSE, seen, 1.).kind == 'GAZE'
    assert p.plan_next_target(grid, G, POSE, seen, 2.).kind == 'TRANSIT'


def test_one_inspection_at_a_frontier_stop_before_travelling_on():
    grid = np.zeros(G.shape, np.int8)
    grid[:, 170:] = -1
    grid[130, 100] = grid[70, 100] = 100
    seen = np.zeros_like(grid, np.uint8)
    p = Planner()
    assert p.plan_next_target(grid, G, POSE, seen, 0.).kind == 'FRONTIER'
    inspect = p.plan_next_target(grid, G, POSE, seen, 1., at_frontier=True)
    assert inspect.kind == 'GAZE'
    p.record_gaze(inspect.target, 1.)
    assert p.plan_next_target(grid, G, POSE, seen, 2.).kind == 'FRONTIER'
    p.pedestrians = {(.5, 0.): 3.}
    assert p.plan_next_target(grid, G, POSE, seen, 3., at_frontier=True).kind == 'WAIT'


def test_coverage_wedge_occlusion_and_remap():
    a = AstraCoverage()
    a.align(G)
    ranges = np.full(64, 2.5)
    ranges[25:39] = 1.25
    ranges[:20] = 0
    a.update(POSE, ranges)
    assert a.seen[100, 120] and not a.seen[100, 110]
    assert not a.seen[100, 128] and not a.seen[87, 135]
    assert a.seen[112, 135] and not a.seen[100, 80]
    a.mark(POSE, np.array([[1.5, 0.], [.3, 0.], [2.6, 0.]]))
    assert a.seen[100, 130] and not a.seen[100, 106] and not a.seen[100, 152]
    original = a.seen.copy()
    a.align(Geometry((240, 260), .05, (-6.025, -5.525, 0.)))
    np.testing.assert_array_equal(a.seen[10:210, 20:220], original)
    a.align(Geometry((500, 500), .025, (5., -5., pi/2)))
    assert a.seen.sum() == original.sum()
    a.align(G)
    np.testing.assert_array_equal(a.seen, original)


def test_saccade_visibility_and_cooldown():
    p = Planner()
    grid = np.zeros(G.shape, np.int8)
    grid[130, 100] = grid[100, 125] = 100
    seen = np.zeros_like(grid, np.uint8)
    plan = p.plan_next_target(grid, G, POSE, seen, 0.)
    assert plan.kind == 'GAZE' and plan.target == pytest.approx((0., 1.5, pi/2))
    p.record_gaze(plan.target, 1.)
    grid[130, 101] = 100
    assert p.plan_next_target(grid, G, POSE, seen, 60.).kind != 'GAZE'
    assert p.plan_next_target(grid, G, POSE, seen, 61.).kind == 'GAZE'
    grid[110, 90:111] = 100
    assert p.plan_next_target(grid, G, POSE, seen, 62.).kind != 'GAZE'
    grid[110] = 0
    seen[130, 100:102] = 1
    assert p.plan_next_target(grid, G, POSE, seen, 63.).kind != 'GAZE'


def test_coverage_and_done():
    grid = np.zeros(G.shape, np.int8)
    seen = np.ones_like(grid, np.uint8)
    seen[:, 150:] = 0
    p = Planner()
    plan = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert plan.kind == 'COVERAGE' and plan.astra_coverage_ratio == .75
    assert 1 <= hypot(plan.target[0]-3.725, plan.target[1]+.025) <= 2.2
    seen[:] = 1
    assert p.plan_next_target(grid, G, POSE, seen, 2.).kind == 'DONE'


def test_latency():
    grid = np.zeros(G.shape, np.int8)
    grid[:, 190:] = -1
    grid[10:180:27, 15:180:29] = 100
    p = Planner(gaze_enabled=False)
    a = AstraCoverage()
    a.align(G)
    ranges = np.full(64, 2.4)
    start = perf_counter()
    for _ in range(200):
        a.update(POSE, ranges)
    wedge = (perf_counter()-start)*5
    start = perf_counter()
    for t in range(100):
        plan = p.plan_next_target(grid, G, POSE, a.seen, t)
    ms = (perf_counter()-start)*10
    print(f'wedge {wedge:.3f} ms, planner {ms:.3f} ms')
    assert plan.kind == 'FRONTIER' and plan.plan_ms > 0
    assert ms < 10 and wedge < .5


def test_pedestrian_track_and_departure():
    from wheeltec_explore.esdf_planner import pedestrian_centres
    angles = np.linspace(-pi, pi, 540, endpoint=False)
    # Isolated round return at 1.5 m in front of a planar wall.
    ranges = 3/np.maximum(.01, np.cos(angles))
    hit = abs(angles) < np.arcsin(.2/1.5)
    ranges[hit] = 1.5*np.cos(angles[hit])-np.sqrt(.2**2-(1.5*np.sin(angles[hit]))**2)
    centres = pedestrian_centres(ranges, angles)
    np.testing.assert_allclose(centres, [[1.5, 0]], atol=.04)
    grid = np.zeros(G.shape, np.int8)
    seen = np.ones_like(grid, np.uint8)
    seen[:, 135:] = 0
    seen[:100, :] = 0
    p = Planner()
    plan = p.plan_next_target(grid, G, POSE, seen, 1., departure=0.)
    assert plan.target and plan.target[1] > .6
    seen.fill(0)
    assert p.plan_next_target(grid, G, POSE, seen, 2., departure=0.).target is None


def test_traffic_requires_displacement_and_expires():
    p = Planner()
    p.track(POSE, [(1., 0.), (1.03, .01)], 0.)
    assert p.traffic(G, 1.) is None
    p.track(POSE, [(1., .15), (1., .28), (1., .45)], 1.)
    field = p.traffic(G, 2.)
    assert field[105, 121] < .15 and field[100, 100] > .9
    assert p.traffic(G, 102.) is None


def test_cross_traffic_only_viewpoint_waits_for_person_then_reopens():
    grid = np.zeros(G.shape, np.int8)
    seen = np.ones_like(grid, np.uint8)
    seen[:, 160:] = 0
    p = Planner()
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-120)*.05, g.shape)
    assert p.plan_next_target(grid, G, POSE, seen, 1., yield_gaze=True).kind == 'WAIT'
    stage = p.plan_next_target(grid, G, POSE, seen, 2.)
    assert stage.kind == 'TRANSIT' and 0 < stage.target[0] <= .38
    plan = p.plan_next_target(grid, G, stage.target, seen, 2.5)
    assert plan.kind == 'COVERAGE' and plan.target[0] >= 1.49
    grid[:, 120] = 100
    assert p.plan_next_target(grid, G, POSE, seen, 3.).kind == 'DONE'


def test_no_saccade_on_shuttle_line():
    grid = np.zeros(G.shape, np.int8)
    grid[130, 100] = 100
    p = Planner()
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-100)*.05, g.shape)
    assert p.plan_next_target(grid, G, POSE, np.zeros_like(grid, np.uint8), 0.).kind != 'GAZE'


def test_detour_uses_open_end_of_track_and_keeps_wall_crossing_available():
    grid = np.zeros(G.shape, np.int8)
    seen = np.ones_like(grid, np.uint8)
    seen[:, 160:] = 0
    p = Planner()
    y, x = np.indices(G.shape)
    p.traffic = lambda g, now: np.hypot(x-120, np.maximum(abs(y-100)-18, 0))*.05
    plan = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert plan.kind == 'TRANSIT' and abs(plan.target[1]) > .9
    assert plan.target[0] < 1.0
    assert p.plan_next_target(grid, G, POSE, seen, 2., yield_gaze=True).kind == 'TRANSIT'
    p.pedestrians = {(.4, 0.): 2.}
    assert p.plan_next_target(grid, G, POSE, seen, 2.1).kind == 'WAIT'
    assert p.plan_next_target(grid, G, POSE, seen, 3.01).kind == 'TRANSIT'
    # A pedestrian on the path is blocked by segment checking outside the near-robot gate.
    x0, y0 = plan.target[:2]
    scale = 1.1/hypot(x0, y0)
    p.pedestrians = {(x0*scale, y0*scale): 4.}
    assert not p._person_near_robot(POSE, 4.)
    assert p._busy_crossing(POSE, plan.target, 4.)
    wait = p.plan_next_target(grid, G, POSE, seen, 4.)
    assert wait.kind == 'WAIT' and wait.wait_cause == 'detour'
    p.pedestrians = {(-1.5, 0.): 4.1}
    assert p.plan_next_target(grid, G, POSE, seen, 4.1).kind == 'TRANSIT'


def test_detour_does_not_send_robot_back_if_only_visible_stop_is_behind():
    safe = np.zeros(G.shape, bool)
    safe[100, 80:106] = True
    safe[100:131, 105] = True
    esdf = np.where(safe, .25, 0.)
    esdf[100, 80:94] = .5
    traffic = np.ones(G.shape)
    assert Planner()._detour(G, 100, 100, 105, 130, safe, esdf, traffic) is None


def test_recent_lidar_motion_blocks_only_while_crossing_is_busy():
    grid = np.zeros(G.shape, np.int8)
    seen = np.ones_like(grid, np.uint8)
    seen[:, 160:] = 0
    p = Planner()
    p.track(POSE, [(1., y) for y in np.arange(-5., 5., .1)], 0.)
    assert p.plan_next_target(grid, G, POSE, seen, .3).kind == 'WAIT'
    stage = p.plan_next_target(grid, G, POSE, seen, 1.1)
    assert stage.kind == 'TRANSIT' and 0 < stage.target[0] <= .38
    assert p.plan_next_target(grid, G, stage.target, seen, 1.6).kind == 'COVERAGE'


def test_busy_crossing_uses_recent_positions_not_shuttle_history():
    p = Planner()
    goal = (2., 0., 0.)
    p.track(POSE, [(1., 0.)], 0.)
    assert p._busy_crossing(POSE, goal, .3)
    assert not p._busy_crossing(POSE, goal, 1.1)
    # The current position has cleared the segment; the old crossing hit must expire.
    p.track(POSE, [(1., 1.)], 1.1)
    assert not p._busy_crossing(POSE, goal, 1.4)
    p.track(POSE, [(1., .8)], 1.4)
    assert p._busy_crossing(POSE, goal, 1.7)


def test_stage_then_dash_to_opposite_curb_before_distant_view():
    grid = np.zeros(G.shape, np.int8)
    grid[:, 194:] = -1
    seen = np.ones_like(grid, np.uint8)
    p = Planner()
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-125)*.05, g.shape)
    stage = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert stage.kind == 'TRANSIT'
    assert stage.target == pytest.approx((.60, 0., 0.))
    # A person near the distant view but clear of the crossing must not block it.
    p.pedestrians = {(3., 0.): 2.}
    dash = p.plan_next_target(grid, G, stage.target, seen, 2.)
    assert dash.kind == 'TRANSIT'
    assert dash.target[:2] == pytest.approx((1.90, 0.))
    assert hypot(*np.subtract(dash.target[:2], stage.target[:2])) <= 1.45
    p.pedestrians = {(1.25, .8): 3.}
    assert not p._person_near_robot(stage.target, 3.)
    wait = p.plan_next_target(grid, G, stage.target, seen, 3.)
    assert wait.kind == 'WAIT' and wait.wait_cause == 'crossing'
    assert p.plan_next_target(grid, G, dash.target, seen, 4.).kind == 'FRONTIER'


def test_busy_lane_reinspection_from_safe_side():
    grid = np.zeros(G.shape, np.int8)
    grid[92:96, 120] = 100
    seen = np.ones_like(grid, np.uint8)
    seen[:, 160:] = 0
    p = Planner()
    p.track(POSE, [(1., y) for y in np.arange(-5., 5., .1)], 0.)
    plan = p.plan_next_target(grid, G, POSE, seen, .3)
    assert plan.kind == 'RECHECK' and plan.target[0] <= .51
    assert hypot(*plan.target[:2]) > .35


@pytest.fixture(params=['GAZE', 'FRONTIER', 'COVERAGE'])
def departure_scene(request):
    kind = request.param
    grid = np.zeros(G.shape, np.int8)
    seen = np.zeros_like(grid, np.uint8)
    if kind == 'GAZE':
        grid[130, 100] = 100
    elif kind == 'FRONTIER':
        grid[:, 160:] = -1
    else:
        seen[:, :150] = 1
    return kind, grid, seen


def test_pedestrian_track_clearance_at_stop(departure_scene):
    kind, grid, seen = departure_scene
    p = Planner()
    traffic = np.full(G.shape, .61)
    p.traffic = lambda g, now: traffic
    assert p.plan_next_target(grid, G, POSE, seen, 1.).target is None
    traffic.fill(.62)
    assert p.plan_next_target(grid, G, POSE, seen, 2.).kind == kind


def test_live_person_blocks_departure_even_without_established_track(departure_scene):
    kind, grid, seen = departure_scene
    p = Planner()
    p.pedestrians = {(.94, 0.): 0.}
    wait = p.plan_next_target(grid, G, POSE, seen, .89)
    assert wait.kind == 'WAIT' and wait.target is None and wait.wait_cause == 'near'
    assert p.plan_next_target(grid, G, POSE, seen, .90).kind == kind
    p.pedestrians = {(0., 1.5): 1.}
    assert p.plan_next_target(grid, G, POSE, seen, 1.).kind == kind
    p.pedestrians = {(0., 1.5): 1.1}
    assert p.plan_next_target(grid, G, POSE, seen, 1.1).kind == kind


def test_deferred_is_not_reported_as_live_traffic_or_completion():
    grid = np.zeros(G.shape, np.int8)
    seen = np.ones_like(grid, np.uint8)
    p = Planner()
    p.deferred = [(0., 0., 3.)]
    wait = p.plan_next_target(grid, G, POSE, seen, 2.)
    assert wait.kind == 'WAIT' and wait.wait_cause == 'deferred'
    done = p.plan_next_target(grid, G, POSE, seen, 3.)
    assert done.kind == 'DONE' and not done.wait_cause


def test_detour_requires_pedestrian_clearance_at_lane_and_stop():
    safe = np.zeros(G.shape, bool)
    safe[100, 100:131] = True
    esdf = np.full(G.shape, .5)
    traffic = np.full(G.shape, .61)
    p = Planner()
    assert p._detour(G, 100, 100, 130, 100, safe, esdf, traffic) is None
    traffic.fill(.62)
    traffic[:, 105] = .49
    assert p._detour(G, 100, 100, 130, 100, safe, esdf, traffic) is None
    traffic[:, 105] = .50
    assert p._detour(G, 100, 100, 130, 100, safe, esdf, traffic) is not None


def test_robot_inside_obstacle_clearance_does_not_deadlock_on_traffic_areas():
    grid = np.zeros(G.shape, np.int8)
    grid[100, 97] = 100  # 0.15 m from POSE: robot cell is inside 0.22 m clearance -> safe[v,u] == False
    grid[:, 160:] = -1
    seen = np.ones_like(grid, np.uint8)
    p = Planner(gaze_enabled=False)
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-130)*.05, g.shape)
    plan = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert plan.kind in ('TRANSIT', 'FRONTIER') and plan.target is not None


def test_narrow_doorway_does_not_pinch_alcove_into_false_done():
    grid = np.zeros(G.shape, np.int8)
    grid[:, 115] = 100
    grid[97:104, 115] = 0  # 0.35 m doorway (esdf = 0.20 m at center, < 0.22 m but > 0.16 m)
    seen = np.zeros_like(grid, np.uint8)
    seen[:, :115] = 1  # Alcove on the robot's side is 100% seen; main hall on right is unseen
    p = Planner(gaze_enabled=False)
    plan = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert plan.kind == 'COVERAGE' and plan.astra_coverage_ratio < .75
    assert plan.clearance_m == .16


def test_relaxed_view_from_tight_corner_is_temporary():
    grid = np.full(G.shape, 100, np.int8)
    grid[96:105, 99:130] = 0  # 10 cm from end wall, 25 cm maximum clearance
    grid[96:105, 130:] = -1
    seen = np.ones_like(grid, np.uint8)
    p = Planner(gaze_enabled=False)
    p.visits = [(.45, 0.)]
    assert p.plan_next_target(grid, G, POSE, seen, 0.).target is None
    plan = p.plan_next_target(grid, G, POSE, seen, 1., relax_level=1)
    assert plan.kind == 'FRONTIER' and .22 <= hypot(*plan.target[:2]) < .36
    assert (plan.clearance_m, plan.stop_m) == (.13, .20)
    assert p.plan_next_target(grid, G, POSE, seen, 2.).target is None
    p.pedestrians = {(.5, 0.): 3.}
    assert p.plan_next_target(grid, G, POSE, seen, 3., relax_level=2).kind == 'WAIT'


def test_relaxed_snap_reaches_free_pocket_beyond_normal_radius():
    grid = np.full(G.shape, -1, np.int8)
    grid[80:121, 112:145] = 0
    seen = np.ones_like(grid, np.uint8)
    p = Planner(gaze_enabled=False)
    assert p.plan_next_target(grid, G, POSE, seen, 0.).target is None
    assert p.plan_next_target(grid, G, POSE, seen, 1., relax_level=1).kind == 'FRONTIER'


def test_escape_pose_uses_visible_clearance_and_live_scan():
    grid = np.zeros(G.shape, np.int8)
    grid[:, :96] = 100  # 25 cm leaves space to choose a turn.
    grid[:96, :] = 100
    p = Planner()
    x, y, a = p.escape_pose(grid, G, POSE)
    assert .25 <= hypot(x, y) <= .90 and min(x, y) >= .60 - 1e-6
    assert a == pytest.approx(np.arctan2(y, x))
    angles = np.linspace(-pi, pi, 540, endpoint=False)
    p.scan_edges(POSE, np.where(angles > .4, .35, 2.), angles)
    assert p.escape_pose(grid, G, POSE)[2] < .4


def test_escape_pose_does_not_cross_wall_or_select_unknown():
    grid = np.full(G.shape, -1, np.int8)
    grid[98:103, 98:120] = 0
    grid[:, 103] = 100
    assert Planner().escape_pose(grid, G, POSE) is None


def test_frontier_view_requires_sight_not_just_maximum_clearance():
    # The wider stop (left) is behind a wall. The right stop sees the frontier.
    grid = np.zeros(G.shape, np.int8)
    grid[:, 110] = 100
    esdf = np.zeros(G.shape)
    esdf[100, [100, 115]] = [.50, .35]
    args = ('FRONTIER', [(130, 100, 8)], .65, 1.8, np.ones(2, bool), G,
            np.array([100, 100]), np.array([100, 115]), np.ones(2), esdf, grid)
    assert Planner._view(*args)[0] == 1
    grid[:, 120] = 100
    assert Planner._view(*args) is None


def test_prefer_view_outside_live_yield_radius_when_alternatives_exist():
    # The current pose is 70 cm from a shuttle path; a stop along it gets
    # interrupted on every pass. An equally close view exists further away.
    grid = np.zeros(G.shape, np.int8)
    seen = np.ones_like(grid, np.uint8)
    grid[:, :60] = 100  # A wall makes the closer-to-lane stop slightly wider.
    seen[98:103, 136:141] = 0
    p = Planner(gaze_enabled=False, target_astra_coverage=1.)
    lane = np.broadcast_to(abs(np.arange(200)[:, None]-86)*G.res, G.shape)
    p.traffic = lambda g, now: lane
    plan = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert plan.kind == 'COVERAGE'
    assert plan.target[1] + .70 >= .95


def test_open_crossing_to_frontier_before_local_floor_sweep():
    grid = np.zeros(G.shape, np.int8)
    grid[:, 170:] = -1
    seen = np.ones_like(grid, np.uint8)
    seen[:, :50] = 0
    p = Planner(gaze_enabled=False)
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-120)*G.res, g.shape)
    plan = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert plan.kind == 'TRANSIT' and 0 < plan.target[0] < 1.
    p.pedestrians = {(.6, 0.): 2.}
    assert p.plan_next_target(grid, G, POSE, seen, 2.).kind == 'WAIT'


def test_curb_already_within_navigation_tolerance():
    # The far curb is beyond the short crossing range. Reissuing an accepted
    # 15 cm approach produces a zero-motion loop instead of planning onward.
    y, x = np.indices(G.shape)
    traffic = abs(x-125)*G.res
    areas = np.where(x < 125, 1, 2)
    safe = np.ones(G.shape, bool)
    esdf = np.ones(G.shape)
    esdf[:, 138:146] = .25
    args = (areas, safe, esdf, traffic)
    step = Planner._crossing_waypoint
    assert step(G, (.45, 0., 0.), (4., 0., 0.), 109, 100, 180, 100, *args) is None
    assert step(G, (.4, 0., 0.), (4., 0., 0.), 108, 100, 180, 100, *args)[0] == pytest.approx(.60)


@pytest.mark.parametrize('full_lane', [True, False])
def test_failed_transit_is_not_reissued_until_expiry(full_lane):
    grid = np.zeros(G.shape, np.int8)
    seen = np.ones_like(grid, np.uint8)
    seen[:, 160:] = 0
    p = Planner()
    y, x = np.indices(G.shape)
    extent = 100 if full_lane else 18
    p.traffic = lambda g, now: np.hypot(x-120, np.maximum(abs(y-100)-extent, 0))*G.res
    first = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert first.kind == 'TRANSIT'
    p.fail(first.target, 1.)
    second = p.plan_next_target(grid, G, POSE, seen, 2.)
    assert hypot(*np.subtract(second.target[:2], first.target[:2])) >= .45
    assert p.plan_next_target(grid, G, POSE, seen, 92.).target == first.target


def test_do_not_resend_a_reached_curb_after_a_short_interruption():
    grid = np.zeros(G.shape, np.int8)
    grid[:, 194:] = -1
    seen = np.ones_like(grid, np.uint8)
    p = Planner()
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-125)*G.res, g.shape)
    first = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert first.kind == 'TRANSIT'
    p.visits.append(first.target[:2])
    second = p.plan_next_target(grid, G, (.36, 0., 0.), seen, 2.)
    assert hypot(*np.subtract(second.target[:2], first.target[:2])) >= .55


def test_curb_does_not_send_us_back_when_the_only_forward_stop_is_occupied():
    # Already on the edge of a lane. The only remaining same-side stop
    # would turn the robot back along it, away from the opening.
    y, x = np.indices(G.shape)
    traffic = abs(y-115)*G.res
    areas = np.where(y < 115, 1, 2)
    safe = np.ones(G.shape, bool)
    stops = np.zeros(G.shape)
    stops[100, 87] = .4
    args = (G, POSE, (2., 3., 0.), 100, 100, 140, 160, areas, safe, stops, traffic)
    assert Planner._crossing_waypoint(*args) is None
    stops[97, 106] = .4  # 34 cm detour for only 3 cm of progress.
    assert Planner._crossing_waypoint(*args) is None
    stops[100, 113] = .4
    assert Planner._crossing_waypoint(*args)[:2] == pytest.approx((.65, 0.))


def test_same_side_curb_cannot_require_another_crossing_or_wall_detour():
    # Although connected around the end of an obstacle, a staging waypoint
    # is only useful if its approach does not itself need a detour.
    y, x = np.indices(G.shape)
    traffic = abs(y-115)*G.res
    areas = np.where(y < 115, 1, 2)
    safe = np.ones(G.shape, bool)
    stops = np.zeros(G.shape)
    stops[100, 135] = .4
    args = (G, POSE, (2., 3., 0.), 100, 100, 140, 160, areas, safe, stops, traffic)
    safe[100, 110] = False
    assert Planner._crossing_waypoint(*args) is None
    safe[100, 110] = True
    traffic[100, 110] = .3
    assert Planner._crossing_waypoint(*args) is None
    traffic[100, 110] = .75
    assert Planner._crossing_waypoint(*args)[:2] == pytest.approx((1.75, 0.))


def test_gaze_cooldown_survives_a_one_cell_shift_across_bin_boundary():
    p = Planner()
    grid = np.zeros(G.shape, np.int8)
    seen = np.zeros_like(grid, np.uint8)
    grid[130, 104] = 100  # x=0.20, one cell from the measured x=0.15
    p.record_gaze((.15, 1.5, 0.), 1.)
    assert p._gaze(grid, G, POSE, seen, 2.) is None
    grid[130, 112] = 100
    assert p._gaze(grid, G, POSE, seen, 2.)[:2] == pytest.approx((.60, 1.5))
    grid[130, 112] = 0
    assert p._gaze(grid, G, POSE, seen, 61.)[:2] == pytest.approx((.20, 1.5))


@pytest.mark.parametrize('crossing', [True, False])
def test_transit_stop_leaves_space_to_turn_after_early_arrival(crossing):
    y, x = np.indices(G.shape)
    traffic = abs(x-125)*G.res
    areas = np.where(x < 125, 1, 2)
    safe = np.ones(G.shape, bool)
    p = Planner()

    def step(clearance):
        esdf = np.full(G.shape, clearance)
        if crossing:
            return p._crossing_waypoint(G, POSE, (4., 0., 0.), 100, 100, 180, 100,
                                        areas, safe, esdf, traffic)
        return p._detour(G, 100, 100, 120, 100, safe, esdf, np.ones(G.shape))

    assert step(.30) is None
    assert step(.36) is not None


def test_sweep_here_when_only_the_crossing_is_busy():
    grid = np.zeros(G.shape, np.int8)
    grid[:, 170:] = -1
    seen = np.ones_like(grid, np.uint8)
    seen[90:110, 55:70] = 0
    p = Planner(gaze_enabled=False, target_astra_coverage=1.)
    p.traffic = lambda g, now: np.broadcast_to(abs(np.arange(200)-120)*G.res, g.shape)
    p.pedestrians = {(1., 0.): 2.}
    local = p.plan_next_target(grid, G, POSE, seen, 2.)
    assert local.kind == 'COVERAGE' and local.target[0] < 0.
    assert p.plan_next_target(grid, G, POSE, seen, 3.).kind == 'TRANSIT'
    p.pedestrians = {(.89, 0.): 3.}
    assert p.plan_next_target(grid, G, POSE, seen, 3.).wait_cause == 'near'
    p.pedestrians = {(1., 0.): 4.}
    seen.fill(1)
    assert p.plan_next_target(grid, G, POSE, seen, 4.).wait_cause == 'crossing'


def test_near_curb_prices_the_approach_as_well_as_the_remaining_leg():
    # The second stop is closer to the view, but sends us away from a straight crossing.
    areas = np.ones(G.shape, np.int32)
    areas[:, 140:] = 2
    safe = np.ones(G.shape, bool)
    traffic = np.full(G.shape, 2.)
    traffic[100, 117] = traffic[83, 123] = .75
    esdf = np.ones(G.shape)
    via = Planner._crossing_waypoint(G, POSE, (2.9, 0., 0.), 100, 100, 158, 100,
                                     areas, safe, esdf, traffic)
    assert via[:2] == pytest.approx((.85, 0.))
    esdf[100, 117] = .25
    alternate = Planner._crossing_waypoint(G, POSE, (2.9, 0., 0.), 100, 100, 158, 100,
                                           areas, safe, esdf, traffic)
    assert alternate[:2] == pytest.approx((1.15, -.85))


def test_escape_in_tight_corner_uses_forward_gap_without_swinging_out():
    # At 15 cm even a stationary 45° turn sweeps the rear corner into the wall.
    p = Planner()
    grid = np.zeros(G.shape, np.int8)
    grid[:, :98] = grid[:98, :] = 100
    step = p.escape_pose(grid, G, POSE)
    assert step[0] > 0 and abs(step[2]) <= .35
    grid[:, 104] = 100
    assert p.escape_pose(grid, G, POSE) is None


def test_gaze_uses_observation_clearance_not_just_passage_width():
    p = Planner()
    grid = np.zeros(G.shape, np.int8)
    grid[130, 100] = 100
    grid[100, 95] = 100  # 25 cm: clear for passage, too tight for a survey spin.
    seen = np.zeros_like(grid, np.uint8)
    assert p.plan_next_target(grid, G, POSE, seen, 1.).kind != 'GAZE'
    grid[100, 95] = 0
    assert p.plan_next_target(grid, G, POSE, seen, 2.).kind == 'GAZE'


@pytest.mark.parametrize('second_across_lane', [False, True])
def test_busy_detour_does_not_hide_an_open_second_frontier(second_across_lane):
    grid = np.zeros(G.shape, np.int8)
    grid[:, 190 if second_across_lane else 170:] = grid[:, :12] = -1
    seen = np.ones(G.shape, np.uint8)
    p = Planner(gaze_enabled=False)
    y, x = np.indices(G.shape)
    # The right frontier needs a detour. The left is independent, even when
    # both are in the same connected component around the end of the lane.
    lane = np.hypot(x-120, np.maximum(abs(y-100)-18, 0))*G.res
    if second_across_lane:
        lane = np.minimum(abs(x-75)*G.res, lane)
    p.traffic = lambda g, now: lane
    right = p.plan_next_target(grid, G, POSE, seen, 0.)
    assert right.kind == 'TRANSIT' and right.target[0] > 0
    dx, dy = right.target[:2]
    s = 1.1/hypot(dx, dy)
    p.pedestrians = {(s*dx, s*dy): 1.}
    other = p.plan_next_target(grid, G, POSE, seen, 1.)
    assert other.kind == ('TRANSIT' if second_across_lane else 'FRONTIER')
    assert other.target[0] < 0
    assert not p._busy_crossing(POSE, other.target, 1.)
    p.pedestrians[-1.1, 0.] = 1.
    assert p.plan_next_target(grid, G, POSE, seen, 1.).kind == 'WAIT'
    assert p.plan_next_target(grid, G, POSE, seen, 2.).target == right.target
    grid[:, :12] = 0
    assert p.plan_next_target(grid, G, POSE, seen, 1.).wait_cause == 'detour'
    assert p.plan_next_target(grid, G, POSE, seen, 2.).target == right.target
