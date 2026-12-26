from types import SimpleNamespace as NS

import numpy as np
import pytest

from sim.eval.metrics import (check_collisions, dynamic_ghost_ratio, floor_clutter_recall, goal_errors,
                              report_collisions, thin_leg_recall, wall_accuracy_p95)


@pytest.fixture
def scene():
    data = np.zeros((80, 100), np.int8)
    origin = NS(position=NS(x=-2, y=-2), orientation=NS(z=0, w=1))
    grid = NS(info=NS(width=100, height=80, resolution=.05, origin=origin), data=data.ravel())
    meta = dict(legs=[dict(x=.525, y=.225, radius=.015), dict(x=-1, y=0, radius=.012)],
                clutter=[dict(x=0, y=1, sx=.25, sy=.3)],
                walls=[dict(x=2, y=0, sx=.1, sy=4)],
                actors=[dict(start=[-1, 0], end=[1, 0], radius=.24, period=8)])
    return data, grid, meta


def test_recall_by_object(scene):
    data, grid, meta = scene
    data[:] = -1
    assert thin_leg_recall(grid, meta) == floor_clutter_recall(grid, meta) == 0
    data[44, 50] = 100
    data[60, 39:42] = 90
    assert thin_leg_recall(grid, meta) == .5
    assert floor_clutter_recall(grid, meta) == 1


def test_walls_in_meters(scene):
    data, grid, meta = scene
    assert np.isinf(wall_accuracy_p95(grid, meta))
    data[:, 77] = 100
    assert wall_accuracy_p95(grid, meta) == pytest.approx(1.95 - 1.875)


def test_ghost_excludes_static_geometry(scene):
    data, grid, meta = scene
    data[40, 20] = 100
    assert dynamic_ghost_ratio(grid, meta) == 0
    data[40, 40] = 100
    assert 0 < dynamic_ghost_ratio(grid, meta) < 1
    data[:] = 100
    assert dynamic_ghost_ratio(grid, meta) == 1


def test_oriented_collisions_and_moving_actor(scene):
    _, _, meta = scene
    footprint = [(-.15, -.118), (-.15, .119), (.146, .119), (.146, -.118)]
    poses = [(1.81, 0, 0), (1.81, 0, np.pi/2), (0, 1, 0), (.525, .225, 0)]
    assert check_collisions(poses, meta, footprint) == [0, 2, 3]
    assert check_collisions([(0, 0, 0, 0), (0, 0, 0, 2)], meta, footprint) == [1]


def test_overlap_runs_keep_gaps_and_simultaneous_objects_without_double_counting(scene, capsys):
    _, _, meta = scene
    meta['clutter'][0]['name'] = 'case_5'
    meta['actors'][0]['name'] = 'walker'
    footprint = [(-.15, -.118), (-.15, .119), (.146, .119), (.146, -.118)]
    # Two visits to the same box, then a moving actor and the leg at (−1, 0).
    poses = [(0., 1., 0., .1), (0., 1., 0., .2), (0., 2., 0., .3),
             (0., 1., 0., .4), (-1., 0., 0., 8.)]
    assert report_collisions(poses, meta, footprint) == [0, 1, 3, 4]
    assert capsys.readouterr().out.splitlines() == [
        '  overlap case_5: 0.100–0.200 s, samples=2, indices=0..1',
        '  overlap case_5: 0.400–0.400 s, samples=1, indices=3..3',
        '  overlap legs[1]: 8.000–8.000 s, samples=1, indices=4..4',
        '  overlap walker: 8.000–8.000 s, samples=1, indices=4..4',
    ]
    assert report_collisions(poses[2:3], meta, footprint) == []
    assert not capsys.readouterr().out


def test_nav2_success_can_still_miss_the_world_target():
    # A perfect map TF and a later good pose must not hide drift at action completion.
    goal = (1., 2., 0.)
    path = [(-1.20, 2., 0., 3.01), (-1., 2., 0., 3.2)]
    meta = {'spawn': [-2, 0, 0]}
    assert goal_errors(goal, goal, 3., path, meta) == pytest.approx((0., .20))
    assert goal_errors(goal, goal, 3.2, path, meta) == pytest.approx((0., 0.))
    for missing in ([], [path[1]]):
        with pytest.raises(ValueError, match='truth'):
            goal_errors(goal, goal, 3., missing, meta)
