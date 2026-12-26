import numpy as np
import pytest

from rc_tracking.depth_geometry import (
    box_depth, depth_to_meters, fallback_bearing, median_depth, pixel_ray, pixel_to_camera)

K = [500, 0, 320, 0, 500, 240, 0, 0, 1]


def test_units():
    assert depth_to_meters(np.array([[1500]], np.uint16), '16UC1')[0, 0] == 1.5
    assert depth_to_meters(np.array([[1.5]], np.float32), '32FC1')[0, 0] == 1.5
    with pytest.raises(ValueError):
        depth_to_meters(np.zeros((1, 1)), 'bgr8')


def test_median_ignores_invalid():
    d = np.full((20, 20), 2.0)
    d[10, 10], d[9, 10], d[10, 9] = 0.0, np.nan, np.inf
    assert median_depth(d, 10, 10) == 2.0


def test_no_depth_returns_none():
    assert median_depth(np.zeros((20, 20)), 10, 10) is None
    assert median_depth(np.full((20, 20), 2.0), 25, 10) is None


def test_back_projection():
    assert pixel_to_camera(320, 240, 2.0, K) == (0.0, 0.0, 2.0)
    assert pixel_to_camera(570, 240, 2.0, K) == (1.0, 0.0, 2.0)


def test_box_depth_uses_centre_and_ignores_invalid():
    d = np.full((100, 100), 4.0)
    d[30:70, 30:70] = 2.0
    d[50, 45:50] = 0.0
    assert box_depth(d, (20, 20, 80, 80)) == 2.0


def test_box_depth_rejects_mixed_background_and_sparse_samples():
    d = np.full((100, 100), 2.0)
    d[:, 50:] = 4.0
    assert box_depth(d, (20, 20, 80, 80)) is None
    s = np.zeros((100, 100))
    s[50, 50] = 2.0
    assert box_depth(s, (20, 20, 80, 80)) is None


def test_ray_matches_pinhole_and_corrects_distortion():
    assert pixel_ray(570, 240, K, []) == pytest.approx((0.5, 0.0, 1.0))
    x, _, _ = pixel_ray(570, 240, K, [0.1, 0, 0, 0, 0])
    assert x < 0.5


def test_fallback_bearing_is_small_and_left_positive():
    assert fallback_bearing(0, 700) == pytest.approx(np.radians(10))
    assert fallback_bearing(700, 700) == pytest.approx(-np.radians(10))
    assert fallback_bearing(350, 700) == 0
