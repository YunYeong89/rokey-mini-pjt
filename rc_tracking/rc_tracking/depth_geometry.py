"""Depth-to-3D math only: no ROS nodes, publishers, or navigation actions."""

import math

import cv2
import numpy as np


def depth_to_meters(depth, encoding):
    """Convert a depth image to float metres (16UC1 is mm, 32FC1 is m)."""
    if encoding in ('16UC1', 'mono16'):
        return np.asarray(depth, dtype=np.float64) / 1000.0
    if encoding == '32FC1':
        return np.asarray(depth, dtype=np.float64)
    raise ValueError(f'unsupported depth encoding: {encoding}')


def median_depth(depth_m, u, v, half=3, min_z=0.2, max_z=5.0, min_valid=5):
    """Return the median valid depth around pixel (u, v), or None."""
    height, width = depth_m.shape
    u, v = int(round(u)), int(round(v))
    if not (0 <= u < width and 0 <= v < height):
        return None
    patch = depth_m[max(0, v - half):v + half + 1, max(0, u - half):u + half + 1]
    valid = patch[np.isfinite(patch) & (patch > min_z) & (patch < max_z)]
    return float(np.median(valid)) if valid.size >= min_valid else None


def pixel_to_camera(u, v, z, k):
    """Back-project a rectified pixel to optical-frame (X, Y, Z) in metres."""
    k = np.asarray(k, dtype=np.float64).reshape(3, 3)
    return (u - k[0, 2]) * z / k[0, 0], (v - k[1, 2]) * z / k[1, 1], z


def box_depth(depth_m, box, min_z=0.2, max_z=5.0, min_fraction=0.3, max_spread=0.3):
    """Median depth of the central half of an xyxy box, or None if it is unreliable."""
    x1, y1, x2, y2 = box
    dx, dy = (x2 - x1) / 4, (y2 - y1) / 4
    height, width = depth_m.shape
    u1, u2 = max(0, round(x1 + dx)), min(width, round(x2 - dx) + 1)
    v1, v2 = max(0, round(y1 + dy)), min(height, round(y2 - dy) + 1)
    patch = depth_m[v1:v2, u1:u2] if u2 > u1 and v2 > v1 else np.empty(0)
    valid = patch[np.isfinite(patch) & (patch > min_z) & (patch < max_z)]
    if valid.size < max(5, min_fraction * patch.size):
        return None
    low, mid, high = np.percentile(valid, [25, 50, 75])
    return float(mid) if high - low <= max_spread else None


def pixel_ray(u, v, k, d):
    """Unit-depth optical-frame ray for a raw pixel, using CameraInfo K and D."""
    k = np.asarray(k, dtype=np.float64).reshape(3, 3)
    d = np.asarray(d, dtype=np.float64)
    if not d.any():
        return (u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], 1.0
    x, y = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), k, d)[0, 0]
    return float(x), float(y), 1.0


def fallback_bearing(u, width, max_angle=math.radians(10)):
    """Small left-positive turn when CameraInfo is missing. Not a measured angle."""
    return -(2 * u / width - 1) * max_angle
