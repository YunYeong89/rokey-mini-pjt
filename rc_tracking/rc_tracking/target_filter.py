"""Observation validity: age, jumps, confirmation and source choice. No ROS."""

import math

FUTURE_TOLERANCE = 0.1


class TargetFilter:
    """Emit a position only after three consistent, distinct, recent frames.

    Times are capture stamps and the ROS clock, in seconds. The last position is
    never re-stamped, so it expires when frames stop.
    """

    def __init__(self, max_age, max_speed, noise, reset_after, confirm=3):
        self.max_age, self.max_speed, self.noise = max_age, max_speed, noise
        self.reset_after, self.confirm = reset_after, confirm
        self.reset()

    def reset(self):
        self.stamp = self.xy = None
        self.count = 0
        self.seen = -math.inf

    def add(self, stamp, xy, now):
        """Return True if the frame was accepted."""
        if stamp <= self.seen or not -FUTURE_TOLERANCE <= now - stamp <= self.max_age:
            return False
        if not all(map(math.isfinite, xy)):
            return False
        self.seen = stamp
        if self.stamp is not None:
            dt = stamp - self.stamp
            if dt > self.reset_after:
                self.count = 0
            elif math.dist(xy, self.xy) > self.max_speed * dt + self.noise:
                if self.count >= self.confirm:
                    return False
                self.count = 0
        self.stamp, self.xy = stamp, tuple(xy)
        self.count += 1
        return True

    def get(self, now):
        if self.count < self.confirm or now - self.stamp > self.max_age:
            return None
        return self.xy


class SourceSelector:
    """Choose the source with the smaller validated error; hold on disagreement."""

    def __init__(self, errors, max_disagreement, switch_count=3):
        self.errors, self.max_disagreement = errors, max_disagreement
        self.switch_count = switch_count
        self.current, self.pending = None, 0

    def select(self, points):
        """Return (source, xy, conflict)."""
        valid = {k: v for k, v in points.items() if v is not None}
        if not valid:
            self.current, self.pending = None, 0
            return None, None, False
        values = list(valid.values())
        if any(math.dist(values[0], v) > self.max_disagreement for v in values[1:]):
            return None, None, True
        best = min(valid, key=lambda k: self.errors[k])
        if self.current not in valid:
            self.current, self.pending = best, 0
        elif best != self.current:
            self.pending += 1
            if self.pending >= self.switch_count:
                self.current, self.pending = best, 0
        else:
            self.pending = 0
        return self.current, valid[self.current], False
