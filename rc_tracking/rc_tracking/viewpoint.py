"""Observation pose selection on a static map: pure functions, no ROS."""

import math

import cv2
import numpy as np

ANGLES = [math.radians(a) for a in (0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180)]


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _facing(x, y, target):
    return x, y, math.atan2(target[1] - y, target[0] - x)


def observation_goal(robot, target, standoff):
    """Point on the robot side of the target at the standoff; None if already closer."""
    d = math.dist(robot[:2], target)
    if d <= standoff or d < 1e-6:
        return None
    return _facing(target[0] + standoff * (robot[0] - target[0]) / d,
                   target[1] + standoff * (robot[1] - target[1]) / d, target)


class GridMap:
    """Occupancy grid queries. Unknown and off-map cells count as blocked."""

    def __init__(self, data, resolution, origin, occupied=25):
        data = np.asarray(data)
        self.resolution, self.origin = resolution, origin
        self.free = (data >= 0) & (data < occupied)
        padded = np.pad(self.free, 1).astype(np.uint8)
        self.distance = cv2.distanceTransform(
            padded, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1] * resolution

    def _cell(self, x, y):
        ox, oy, yaw = self.origin
        dx, dy = x - ox, y - oy
        c, s = math.cos(yaw), math.sin(yaw)
        i = math.floor((-s * dx + c * dy) / self.resolution)
        j = math.floor((c * dx + s * dy) / self.resolution)
        inside = 0 <= i < self.free.shape[0] and 0 <= j < self.free.shape[1]
        return (i, j) if inside else None

    def is_clear(self, x, y, clearance):
        cell = self._cell(x, y)
        return cell is not None and self.distance[cell] >= clearance

    def line_free(self, start, target, stop_short):
        """Static line of sight, ending just before the target itself."""
        length = math.dist(start, target)
        end = max(0.0, length - stop_short)
        for s in np.append(np.arange(0.0, end, self.resolution / 2), end):
            t = s / length if length else 0.0
            cell = self._cell(start[0] + t * (target[0] - start[0]),
                              start[1] + t * (target[1] - start[1]))
            if cell is None or not self.free[cell]:
                return False
        return True


def valid_candidates(grid, robot, target, clearance, radii=(1.5, 1.3, 1.6), stop_short=0.25):
    """Poses around the target, robot side first, that are clear and see the target."""
    base = math.atan2(robot[1] - target[1], robot[0] - target[0])
    poses = []
    for r in radii:
        for a in ANGLES:
            x, y = target[0] + r * math.cos(base + a), target[1] + r * math.sin(base + a)
            if grid.is_clear(x, y, clearance) and grid.line_free((x, y), target, stop_short):
                poses.append(_facing(x, y, target))
    return poses


def path_length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def _segment_distance(p, a, b):
    ab = (b[0] - a[0], b[1] - a[1])
    n = ab[0] ** 2 + ab[1] ** 2
    t = 0.0 if n == 0 else ((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / n
    t = min(1.0, max(0.0, t))
    return math.dist(p, (a[0] + t * ab[0], a[1] + t * ab[1]))


def path_ok(path, goal, target, end_tolerance, keepout):
    """The path must reach the goal and stay outside the keepout circle."""
    if not path or math.dist(path[-1], goal[:2]) > end_tolerance:
        return False
    return all(_segment_distance(target, a, b) >= keepout
               for a, b in zip(path, path[1:] or path))
