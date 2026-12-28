"""Offline, fixed scan correspondences are not required."""
import numpy as np
import pytest

from sim.eval.slip import compare, endpoints, integrate, laser_slice, sample


def test_heading_and_scale_are_separate():
    # A static asymmetric scene, seen again after a +90° turn and 18 cm travel.
    scene = np.array([[1., 2.], [1., -1.], [3., 1.]])
    later = (scene - [.18, 0]) @ [[0, -1], [1, 0]]
    ekf = np.array([[2., 1., np.pi/2], [2., 1.18, np.pi]])
    base, wheel, short, long = compare(scene, later, ekf, np.pi/2 + .1)
    assert base == pytest.approx(0., abs=1e-10)
    assert wheel > .1
    assert short == pytest.approx(.018)
    assert long == pytest.approx(.018)
    # Over-reporting distance favours the shorter projection, not a yaw change.
    ekf[1, 1] = 1.2
    base, wheel, short, long = compare(scene, later, ekf, np.pi/2)
    assert short < base < long
    assert wheel == pytest.approx(base)


def test_filtered_beams_preserve_angles_and_laser_offset():
    scan = type('Scan', (), dict(ranges=[1., np.inf, 2., np.nan, 0., 13.], range_min=.15,
                                range_max=12., angle_min=0., angle_increment=np.pi/4))
    np.testing.assert_allclose(endpoints(scan), [[1.03163, .00009], [.03163, 2.00009]])


def test_interpolate_by_source_time_only():
    times = np.arange(30)*.04
    trace = np.column_stack((times, np.full_like(times, .5)))
    assert np.diff(sample(integrate(trace), .01, 1.01)[:, 0])[0] == pytest.approx(.5)
    assert sample(trace, -.01, .99) is None
    assert sample(trace, .2, 1.2) is None
    assert sample(np.delete(trace, [4, 5], axis=0), .01, 1.01) is None


def test_laser_height_slice_skips_invalid_depth_and_floor():
    k = [250., 0., 1., 0., 250., 4., 0., 0., 1.]
    mm = np.zeros((6, 3), dtype=np.uint16)
    mm[0] = [1000, 0, 3000]
    mm[5] = 1000
    np.testing.assert_allclose(laser_slice(mm, k, 0.), [[1.10709, .00432]])
    assert not len(laser_slice(mm, k, np.radians(1.5)))
