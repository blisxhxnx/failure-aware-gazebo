import numpy as np
import pytest

from failure_aware_monitors.geometry import box_distance, first_intersection, interp_trajectory, remaining_route


def test_box_distance():
    c, h = np.zeros(3), np.array([0.02, 0.02, 0.1])
    assert box_distance((0, 0, 0), c, h) == 0.0
    assert box_distance((0.05, 0, 0), c, h) == pytest.approx(0.03)
    assert box_distance((0.05, 0.06, 0), c, h) == pytest.approx(0.05)


def test_remaining_route_cuts_at_tcp_projection():
    route = [(0, 0, 0), (1, 0, 0), (1, 1, 0)]
    r = remaining_route(route, (0.4, 0.1, 0))
    assert np.allclose(r[0], (0.4, 0, 0)) and np.allclose(r[1:], [(1, 0, 0), (1, 1, 0)])
    r = remaining_route(route, (1.1, 0.5, 0))                 # already on the second segment
    assert np.allclose(r[0], (1, 0.5, 0)) and len(r) == 2


def test_first_intersection_distance_and_clearance():
    route = [(0, 0, 0.1), (0.5, 0, 0.1)]
    hit, dmin = first_intersection(route, (0.3, 0, 0.1), (0.04, 0.04, 0.2), 0.03, step=0.001)
    assert hit == pytest.approx(0.3 - 0.02 - 0.03, abs=0.002) and dmin == 0.0
    hit, dmin = first_intersection(route, (0.3, 0.2, 0.1), (0.04, 0.04, 0.2), 0.03)
    assert hit is None and dmin == pytest.approx(0.18, abs=1e-6)


def test_obstacle_behind_tcp_is_ignored():
    route = [(0, 0, 0.1), (0.5, 0, 0.1)]
    ahead = remaining_route(route, (0.4, 0, 0.1))
    hit, _ = first_intersection(ahead, (0.1, 0, 0.1), (0.04, 0.04, 0.2), 0.03)
    assert hit is None


def test_interp_trajectory():
    t, P = [0.0, 1.0, 3.0], [[0, 0], [1, 2], [3, 2]]
    assert np.allclose(interp_trajectory(t, P, -1), [0, 0])
    assert np.allclose(interp_trajectory(t, P, 0.5), [0.5, 1])
    assert np.allclose(interp_trajectory(t, P, 2.0), [2, 2])
    assert np.allclose(interp_trajectory(t, P, 9), [3, 2])
