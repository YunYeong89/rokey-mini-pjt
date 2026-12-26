"""Calibration from one taped rectangle: pure functions, no ROS.

Corners are A, B, C, D clockwise in the picture, starting top left. The tape measure gives the
shape; the robot, standing on each corner, says where that shape lies on the map.
"""

import math

import cv2
import numpy as np

from rc_tracking.homography import CalibrationError, calibrate

# Mark: (share of AB, share of AD). Middles of AD, BC and the centre only check the result.
MARKS = {'A': (0, 0), 'B': (1, 0), 'C': (1, 1), 'D': (0, 1),
         'AB': (.5, 0), 'BC': (1, .5), 'CD': (.5, 1), 'DA': (0, .5), 'M': (.5, .5)}
CORNERS = ('A', 'B', 'C', 'D')
CHECKS = ('BC', 'DA', 'M')
DIAGONAL_TOLERANCE = 0.05
MIN_COVERAGE = 0.04
# Positions are also accepted this far outside the tape: half its side, at most 0.5 m.
MARGIN_SHARE, MARGIN_M = 0.5, 0.5


def place_on_map(shape, measured):
    """Move and turn `shape` (no scaling) onto the measured points; return (R, t)."""
    a, b = np.asarray(shape, float), np.asarray(measured, float)
    u, _, vt = np.linalg.svd((a - a.mean(0)).T @ (b - b.mean(0)))
    turn = vt.T @ np.diag([1, np.linalg.det(vt.T @ u.T)]) @ u.T
    return turn, b.mean(0) - turn @ a.mean(0)


def usable_area(H, corner_pixels, width_m, height_m):
    """Picture outline of the rectangle grown by the margin, less if the horizon is near."""
    unit = np.float32([MARKS[c] for c in CORNERS])
    view = cv2.getPerspectiveTransform(unit, np.float32(corner_pixels)).astype(float)
    for part in (1, .75, .5, .25, 0):
        a, b = (part * min(MARGIN_SHARE, MARGIN_M / side) for side in (width_m, height_m))
        grown = np.array([[-a, -b, 1], [1 + a, -b, 1], [1 + a, 1 + b, 1], [-a, 1 + b, 1]]) @ view.T
        if (grown[:, 2] < 0.3).any():
            continue
        pixels = grown[:, :2] / grown[:, 2:]
        depth = np.c_[pixels, np.ones(4)] @ np.asarray(H)[2]
        if (depth > 1e-9).all() or (depth < -1e-9).all():
            return pixels.tolist()
    raise CalibrationError('네모를 화면 아래쪽으로 옮기세요')


def calibrate_rectangle(pixels, corners, width_m, height_m, diagonals=(), *,
                        max_error=0.20, **camera):
    """`pixels` maps every mark to (u, v); `corners` maps A-D to robot map (x, y)."""
    missing = [m for m in MARKS if m not in pixels]
    if missing:
        raise CalibrationError(f'화면에서 찍지 않은 표시: {", ".join(missing)}')
    missing = [c for c in CORNERS if c not in corners]
    if missing:
        raise CalibrationError(f'지도 좌표가 없는 꼭짓점: {", ".join(missing)}')
    if not (width_m and height_m and min(width_m, height_m) > 0.2):
        raise CalibrationError('가로와 세로 길이를 m 단위로 입력하세요')
    expected = math.hypot(width_m, height_m)
    for d in diagonals:
        if abs(d - expected) > DIAGONAL_TOLERANCE:
            raise CalibrationError(
                f'직사각형이 아닙니다: 대각선 {d:.2f} m, 계산값 {expected:.2f} m')

    # Seen from above, the picture's downward direction is -y in a right-handed frame.
    shape = {m: (a * width_m, -b * height_m) for m, (a, b) in MARKS.items()}
    turn, shift = place_on_map([shape[c] for c in CORNERS], [corners[c] for c in CORNERS])
    placed = {m: turn @ np.array(p) + shift for m, p in shape.items()}
    errors = {c: math.dist(placed[c], corners[c]) for c in CORNERS}
    worst = max(errors, key=errors.get)
    if errors[worst] >= max_error:
        raise CalibrationError(
            f'로봇으로 잰 꼭짓점이 네모와 맞지 않습니다: {worst} {errors[worst]:.2f} m. '
            '순서와 가로·세로를 확인하세요')
    rows = [(m, *pixels[m], *placed[m], 'check' if m in CHECKS else 'fit') for m in MARKS]
    # Both errors reach the robot, so together they must stay inside the limit.
    result = calibrate(rows, max_error=max_error - errors[worst],
                       min_coverage=MIN_COVERAGE, **camera)
    result['polygon_px'] = usable_area(
        result['H'], [pixels[c] for c in CORNERS], width_m, height_m)
    result['corner_max_error_m'] = float(errors[worst])
    return result
