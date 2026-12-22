import numpy as np
from sim.scripts.sim_sensor_adapter import depth_mm, project_person


def test_astra_cutoffs_and_noise():
    z = np.array([np.nan, np.inf, -np.inf, .5999, .6, 4.5, 4.5001], np.float32)
    rng = np.random.default_rng(2)
    mm = depth_mm(z, rng)
    assert mm.dtype == np.uint16
    assert not mm[[0, 1, 2, 3, 6]].any()
    assert 600 <= mm[4] < 610 and 4200 < mm[5] <= 4500
    for distance in (1, 3):
        mm = depth_mm(np.full((240, 320), distance, np.float32), rng)
        assert abs(mm.std() / (2.5 * distance**2) - 1) < .03


def test_cylinder_visibility():
    depth = np.full((240, 320), 1800, np.uint16)
    k = (286., 286., 159.5, 119.5)
    box = project_person(2, 0, .145, 0, k, depth)
    assert 123 <= box['u1'] <= 126 and 193 <= box['u2'] <= 196
    assert box['v1'] == 0 and 139 <= box['v2'] <= 145
    assert abs(box['depth_m'] - 1.8) < .01
    for x, y in [(-2, 0), (.5, 0), (2, 2), (5.1, 0)]:
        assert project_person(x, y, .145, 0, k, depth) is None
    depth[:] = 950
    assert project_person(2, 0, .145, 0, k, depth) is None


def test_depth_seed_replay():
    z = np.full((240, 320), 2., np.float32)
    stream = np.random.default_rng(77)
    first = depth_mm(z, stream)
    assert not np.array_equal(first, depth_mm(z, stream))
    assert np.array_equal(first, depth_mm(z, np.random.default_rng(77)))
