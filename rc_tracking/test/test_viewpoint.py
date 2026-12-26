import math

import numpy as np
import pytest

from rc_tracking.viewpoint import (
    GridMap, observation_goal, path_length, path_ok, valid_candidates, wrap)


def grid(size_m=10.0, res=0.05, walls=()):
    n = int(size_m / res)
    g = np.zeros((n, n), dtype=np.int8)
    for x0, y0, x1, y1 in walls:
        a = [int(round((v + size_m / 2) / res)) for v in (x0, y0, x1, y1)]
        g[a[1]:a[3], a[0]:a[2]] = 100
    return GridMap(g, res, (-size_m / 2, -size_m / 2, 0.0))


def test_goal_on_x_axis():
    assert observation_goal((0, 0), (4, 0), 1.5) == pytest.approx((2.5, 0, 0))


def test_goal_on_y_axis():
    assert observation_goal((0, 0), (0, 4), 1.5) == pytest.approx((0, 2.5, math.pi / 2))


def test_no_goal_when_already_close():
    assert observation_goal((0, 0), (0, 0), 1.5) is None
    assert observation_goal((0, 0), (1.2, 0), 1.5) is None


def test_wrap():
    assert wrap(3 * math.pi / 2) == pytest.approx(-math.pi / 2)


def test_open_floor_prefers_straight_candidate():
    c = valid_candidates(grid(), (0, 0), (4, 0), clearance=0.3)
    assert c[0] == pytest.approx((2.5, 0, 0))
    for x, y, yaw in c:
        assert yaw == pytest.approx(math.atan2(-y, 4 - x))


def test_blocked_straight_candidate_moves_aside():
    c = valid_candidates(grid(walls=[(2.3, -0.2, 2.7, 0.2)]), (0, 0), (4, 0), clearance=0.3)
    assert c and all(math.dist(p[:2], (2.5, 0)) > 0.3 for p in c)


def test_candidate_behind_wall_is_rejected():
    g = grid(walls=[(3.0, -3.0, 3.1, 3.0)])
    c = valid_candidates(g, (0, 0), (4, 0), clearance=0.3)
    assert c and all(p[0] > 3.1 for p in c)


def test_line_of_sight_stops_short_of_target():
    g = grid(walls=[(3.9, -0.1, 4.1, 0.1)])
    assert g.line_free((2.5, 0), (4, 0), stop_short=0.25)
    assert not g.line_free((2.5, 0), (4.9, 0), stop_short=0.25)


def test_unknown_and_outside_are_blocked():
    g = np.full((20, 20), -1, dtype=np.int8)
    m = GridMap(g, 0.05, (0, 0, 0))
    assert not m.is_clear(0.5, 0.5, 0.1)
    assert not grid().is_clear(50, 0, 0.1)
    assert not grid().is_clear(4.95, 0, 0.3)


def test_rotated_map_origin():
    g = np.zeros((100, 100), dtype=np.int8)
    m = GridMap(g, 0.05, (0, 0, math.pi / 2))
    assert m.is_clear(-2.5, 2.5, 0.3)
    assert not m.is_clear(2.5, 2.5, 0.3)


def test_path_checks():
    goal, target = (2.5, 0, 0), (4, 0)
    good = [(0, 0), (1, 0), (2.45, 0)]
    assert path_ok(good, goal, target, end_tolerance=0.25, keepout=0.8)
    assert not path_ok(good[:2], goal, target, end_tolerance=0.25, keepout=0.8)
    assert not path_ok([(0, 0), (4, 0.5), (2.5, 0)], goal, target, 0.25, 0.8)
    assert not path_ok([], goal, target, 0.25, 0.8)
    assert path_length(good) == pytest.approx(2.45)


def test_path_segment_through_keepout_detected():
    assert not path_ok([(4, -2), (4, 2), (2.5, 0)], (2.5, 0, 0), (4, 0), 0.25, 0.8)
