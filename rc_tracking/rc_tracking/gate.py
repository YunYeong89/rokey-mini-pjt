"""Velocity gate logic: closed unless armed and every input is alive. No ROS."""

import math


class Gate:
    def __init__(self, max_vx, max_wz, dry_run=False, heartbeat_timeout=0.5, scan_timeout=0.5):
        self.max_vx, self.max_wz, self.dry_run = max_vx, max_wz, dry_run
        self.heartbeat_timeout, self.scan_timeout = heartbeat_timeout, scan_timeout
        self.armed, self.reason = False, '운영자 재개 전'
        self.healthy = False
        self.heartbeat_at = self.scan_at = -math.inf
        self.scan_stamp = None

    def heartbeat(self, now, healthy):
        self.heartbeat_at, self.healthy = now, healthy

    def scan(self, now, stamp):
        if stamp != self.scan_stamp:
            self.scan_at, self.scan_stamp = now, stamp

    def _fault(self, now):
        if now - self.heartbeat_at > self.heartbeat_timeout:
            return 'heartbeat 끊김'
        if not self.healthy:
            return '추적 노드 안전 정지'
        if now - self.scan_at > self.scan_timeout:
            return 'scan 끊김'
        return None

    def arm(self, now):
        fault = 'dry_run' if self.dry_run else self._fault(now)
        if fault:
            return False, fault
        self.armed, self.reason = True, ''
        return True, '이동 허용'

    def close(self, reason):
        """Return the reason only when this closes an open gate."""
        was_armed, self.armed, self.reason = self.armed, False, reason
        return reason if was_armed else None

    def check(self, now):
        fault = self._fault(now) if self.armed else None
        return self.close(fault) if fault else None

    def output(self, now, vx, wz):
        """Limited forward-only command, or None when nothing may be published."""
        if not self.armed or self._fault(now) or not (math.isfinite(vx) and math.isfinite(wz)):
            return None
        return (min(self.max_vx, max(0.0, vx)), min(self.max_wz, max(-self.max_wz, wz)))
