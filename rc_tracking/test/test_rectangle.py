import math

import numpy as np
import pytest

from rc_tracking.homography import CalibrationError, to_map
from rc_tracking.rectangle import CORNERS, MARKS, calibrate_rectangle

CAMERA = {'map_name': 'm', 'camera_id': 'c', 'width': 1280, 'height': 720}
W, H, YAW, ORIGIN = 1.6, 1.2, 0.7, np.array([-5.0, 2.0])


def on_map(a, b):
    """Map position of a rectangle share, for a rectangle turned by YAW."""
    x, y = a * W, -b * H
    c, s = math.cos(YAW), math.sin(YAW)
    return ORIGIN + [c * x - s * y, s * x + c * y]


def pixel(a, b):
    """A slanted view: the far (top) edge looks shorter."""
    w = 1 + 0.35 * (1 - b)
    return 640 + (a - 0.5) * 900 / w, 100 + 1.35 * b * 560 / (1 + 0.35 * b)


def setup(noise=0.0, seed=1):
    rng = np.random.default_rng(seed)
    # A homography fitted to the corners gives consistent pixels for the other marks.
    import cv2
    corners = np.float32([MARKS[c] for c in CORNERS])
    view = cv2.getPerspectiveTransform(corners, np.float32([pixel(*p) for p in corners]))
    pixels = {m: tuple(cv2.perspectiveTransform(np.float32([[p]]), view)[0, 0])
              for m, p in MARKS.items()}
    return pixels, {c: tuple(on_map(*MARKS[c]) + rng.normal(0, noise, 2)) for c in CORNERS}


def test_turned_rectangle_gives_true_map_positions():
    pixels, corners = setup()
    c = calibrate_rectangle(pixels, corners, W, H, (2.0, 2.0), **CAMERA)
    assert c['check_max_error_m'] < 1e-3 and c['corner_max_error_m'] < 1e-6
    assert to_map(c, *pixels['M']) == pytest.approx(tuple(on_map(.5, .5)), abs=1e-3)
    assert c['fit_points'] == 6 and c['check_points'] == 3


def test_corners_recorded_in_wrong_order_are_refused():
    pixels, corners = setup()
    corners['A'], corners['B'] = corners['B'], corners['A']
    with pytest.raises(CalibrationError, match='순서'):
        calibrate_rectangle(pixels, corners, W, H, **CAMERA)


def test_wrong_length_or_skewed_tape_is_refused():
    pixels, corners = setup()
    with pytest.raises(CalibrationError, match='가로·세로'):
        calibrate_rectangle(pixels, corners, W + 0.7, H, **CAMERA)
    with pytest.raises(CalibrationError, match='직사각형'):
        calibrate_rectangle(pixels, corners, W, H, (2.0, 2.2), **CAMERA)


def test_badly_clicked_check_mark_is_refused():
    pixels, corners = setup()
    pixels['M'] = (pixels['M'][0] + 200, pixels['M'][1])
    with pytest.raises(CalibrationError, match='검증점'):
        calibrate_rectangle(pixels, corners, W, H, **CAMERA)


def test_missing_input_is_named():
    pixels, corners = setup()
    with pytest.raises(CalibrationError, match='CD'):
        calibrate_rectangle({k: v for k, v in pixels.items() if k != 'CD'}, corners, W, H, **CAMERA)
    with pytest.raises(CalibrationError, match='B'):
        calibrate_rectangle(pixels, {k: v for k, v in corners.items() if k != 'B'}, W, H, **CAMERA)
    with pytest.raises(CalibrationError, match='가로'):
        calibrate_rectangle(pixels, corners, None, H, **CAMERA)


def view_of(share):
    """Pixels and corners of a smaller rectangle about the same centre."""
    import cv2
    corners = np.float32([MARKS[c] for c in CORNERS])
    view = cv2.getPerspectiveTransform(corners, np.float32([pixel(*p) for p in corners]))
    small = {m: (.5 + share * (a - .5), .5 + share * (b - .5)) for m, (a, b) in MARKS.items()}
    pixels = {m: tuple(cv2.perspectiveTransform(np.float32([[p]]), view)[0, 0])
              for m, p in small.items()}
    return view, pixels, {c: tuple(on_map(*small[c])) for c in CORNERS}


def test_quarter_size_tape_also_covers_the_floor_around_it():
    import cv2
    view, pixels, corners = view_of(.5)
    c = calibrate_rectangle(pixels, corners, W / 2, H / 2, **CAMERA)

    def seen(a, b):
        return to_map(c, *cv2.perspectiveTransform(np.float32([[[a, b]]]), view)[0, 0])
    assert seen(.05, .05) == pytest.approx(tuple(on_map(.05, .05)), abs=5e-3)
    assert seen(-.2, .5) is None
