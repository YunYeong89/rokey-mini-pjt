"""Pixel-to-floor calibration: pure functions, no ROS."""

import csv
import math
import os

import cv2
import numpy as np
import yaml

COLUMNS = ['id', 'u_px', 'v_px', 'x_m', 'y_m', 'split']
RANSAC_M = 0.10
MIN_FIT, MIN_CHECK = 6, 3
MIN_IMAGE_COVERAGE = 0.10


class CalibrationError(ValueError):
    pass


def read_points_csv(path):
    with open(path, newline='', encoding='utf-8-sig') as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != COLUMNS:
            raise CalibrationError(f'CSV 헤더는 {",".join(COLUMNS)} 이어야 합니다')
        rows = []
        for r in reader:
            try:
                values = [float(r[k]) for k in COLUMNS[1:5]]
            except (TypeError, ValueError) as e:
                raise CalibrationError(f'{r["id"]}: 숫자가 아닌 값') from e
            if not all(map(math.isfinite, values)) or r['split'] not in ('fit', 'check'):
                raise CalibrationError(f'{r["id"]}: 값 또는 split이 잘못되었습니다')
            rows.append((r['id'], *values, r['split']))
    return rows


def write_points_csv(path, rows):
    with open(f'{path}.tmp', 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        writer.writerows(rows)
    os.replace(f'{path}.tmp', path)


def _project(H, uv):
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(uv, np.asarray(H, dtype=np.float64)).reshape(-1, 2)


def _check_matrix(H, polygon):
    H = np.asarray(H, dtype=np.float64)
    if H.shape != (3, 3) or not np.isfinite(H).all() or abs(np.linalg.det(H)) < 1e-12:
        raise CalibrationError('잘못된 변환 행렬입니다')
    # The horizon (w = 0) must not cross the calibrated area.
    w = np.c_[np.asarray(polygon, dtype=np.float64), np.ones(len(polygon))] @ H[2]
    if not (np.all(w > 1e-9) or np.all(w < -1e-9)):
        raise CalibrationError('변환 행렬의 지평선이 보정 영역을 지납니다')


def _spread_ok(points):
    s = np.linalg.svd(points - points.mean(axis=0), compute_uv=False)
    return s[1] > 0.05 * s[0]


def calibrate(rows, *, map_name, camera_id, width, height, max_error=0.20, anchor='bottom',
              min_coverage=MIN_IMAGE_COVERAGE):
    """Fit and validate an image-to-map homography; raise CalibrationError if unusable."""
    fit = np.array([r[1:5] for r in rows if r[5] == 'fit'], dtype=np.float64).reshape(-1, 4)
    check = np.array([r[1:5] for r in rows if r[5] == 'check'], dtype=np.float64).reshape(-1, 4)
    if len(fit) < MIN_FIT or len(check) < MIN_CHECK:
        raise CalibrationError(f'fit {MIN_FIT}점, check {MIN_CHECK}점 이상이 필요합니다')
    uv, xy = fit[:, :2], fit[:, 2:]
    all_uv = np.vstack([uv, check[:, :2]])
    if (all_uv < 0).any() or (all_uv >= [width, height]).any():
        raise CalibrationError('해상도를 벗어난 픽셀이 있습니다')
    if not _spread_ok(uv) or not _spread_ok(xy):
        raise CalibrationError('기준점이 거의 일직선입니다')
    H, mask = cv2.findHomography(uv, xy, cv2.RANSAC, RANSAC_M)
    if H is None:
        raise CalibrationError('변환 행렬을 구하지 못했습니다')
    inlier = mask.ravel().astype(bool)
    if inlier.sum() < max(MIN_FIT, math.ceil(0.8 * len(fit))):
        raise CalibrationError(f'이상점이 너무 많습니다: 정상 {inlier.sum()}/{len(fit)}')
    hull = cv2.convexHull(uv[inlier].astype(np.float32)).reshape(-1, 2)
    if cv2.contourArea(hull) < min_coverage * width * height:
        raise CalibrationError('기준점 범위가 좁습니다')
    _check_matrix(H, hull)
    fit_err = np.linalg.norm(_project(H, uv[inlier]) - xy[inlier], axis=1)
    err = np.linalg.norm(_project(H, check[:, :2]) - check[:, 2:], axis=1)
    if err.max() > max_error:
        raise CalibrationError(f'검증점 최대 오차 {err.max():.3f} m > {max_error:.2f} m')
    return {
        'map_name': map_name, 'camera_id': camera_id,
        'width': int(width), 'height': int(height), 'anchor': anchor,
        'H': H.tolist(), 'polygon_px': hull.tolist(),
        'fit_max_error_m': float(fit_err.max()),
        'check_max_error_m': float(err.max()), 'check_mean_error_m': float(err.mean()),
        'inliers': int(inlier.sum()), 'fit_points': len(fit), 'check_points': len(check),
    }


def to_map(calibration, u, v):
    """Return map (x, y), or None outside the calibrated polygon."""
    polygon = np.asarray(calibration['polygon_px'], dtype=np.float32).reshape(-1, 1, 2)
    if cv2.pointPolygonTest(polygon, (float(u), float(v)), False) < 0:
        return None
    x, y = _project(calibration['H'], [(u, v)])[0]
    return float(x), float(y)


def contact_pixel(box, width, height, anchor='bottom', margin=2):
    """Floor contact approximation for an xyxy box; None if the box is cut by the frame."""
    x1, y1, x2, y2 = box
    if x1 < margin or y1 < margin or x2 > width - margin or y2 > height - margin:
        return None
    return (x1 + x2) / 2, y2 if anchor == 'bottom' else (y1 + y2) / 2


def save_calibration(path, calibration):
    # Replaced in one step: the running point node may read it at any moment.
    with open(f'{path}.tmp', 'w', encoding='utf-8') as f:
        yaml.safe_dump(calibration, f, allow_unicode=True, sort_keys=False)
    os.replace(f'{path}.tmp', path)


def load_calibration(path, *, map_name, camera_id):
    try:
        with open(path, encoding='utf-8') as f:
            c = yaml.safe_load(f)
        if c['map_name'] != map_name:
            raise CalibrationError(f'지도 불일치: {c["map_name"]} != {map_name}')
        if c['camera_id'] != camera_id:
            raise CalibrationError(f'카메라 불일치: {c["camera_id"]} != {camera_id}')
        if c['anchor'] not in ('bottom', 'center') or not math.isfinite(c['check_max_error_m']):
            raise CalibrationError('보정 파일 값이 잘못되었습니다')
        _check_matrix(c['H'], c['polygon_px'])
        return c
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as e:
        if isinstance(e, CalibrationError):
            raise
        raise CalibrationError(f'보정 파일을 읽을 수 없습니다: {e}') from e
