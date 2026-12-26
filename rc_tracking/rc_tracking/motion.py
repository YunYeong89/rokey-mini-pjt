"""Serialises Nav2 goals: one active kind, cancel confirmed before switching."""

import itertools
from dataclasses import dataclass


@dataclass
class _Goal:
    token: int
    kind: str
    payload: object
    state: str     # pending | running | canceling
    since: float


class MotionExecutor:
    """`port` needs send(token, kind, payload) and cancel(token)."""

    def __init__(self, port, timeout=2.0, backoff=1.0):
        self.port, self.timeout, self.backoff = port, timeout, backoff
        self._tokens = itertools.count(1)
        self._active = self._previous = None
        self._failed_kind, self._failed_at, self._now = None, 0.0, 0.0
        self.last = None      # (kind, payload, succeeded) of the last uncancelled goal
        self.fault = None

    @property
    def kind(self):
        return self._active.kind if self._active else None

    @property
    def payload(self):
        return self._active.payload if self._active else None

    def _cancel(self, now):
        self._active.state, self._active.since = 'canceling', now
        self.port.cancel(self._active.token)
        if self._previous:
            self.port.cancel(self._previous.token)

    def _watch(self, now):
        self._now = now
        a = self._active
        if a is None or self.fault or now - a.since <= self.timeout:
            return
        if a.state == 'pending':
            self.fault = 'Nav2 goal 응답 없음'
            self._cancel(now)
        elif a.state == 'canceling':
            self.fault = 'Nav2 취소 확인 실패'

    def stop(self, now):
        self._watch(now)
        if self._active and self._active.state != 'canceling':
            self._cancel(now)

    def request(self, kind, payload, now):
        self._watch(now)
        a = self._active
        if self.fault or (a and a.state == 'canceling'):
            return
        if a and a.kind != kind:
            self._cancel(now)
            return
        if a and (kind == 'spin' or a.state == 'pending' or a.payload == payload):
            return
        if a is None and self._failed_kind == kind and now - self._failed_at < self.backoff:
            return
        self._previous = a
        self._active = _Goal(next(self._tokens), kind, payload, 'pending', now)
        self.last = None
        self.port.send(self._active.token, kind, payload)

    def on_accepted(self, token, accepted):
        a = self._active
        if a is None or token != a.token:
            if accepted:
                self.port.cancel(token)
            return
        if accepted:
            self._previous = None
            if a.state == 'canceling':
                self.port.cancel(token)
            else:
                a.state = 'running'
            return
        self._finish(a, False)
        if self._previous:
            self._active, self._previous = self._previous, None
            self._cancel(self._now)

    def on_result(self, token, succeeded):
        if self._previous and token == self._previous.token:
            self._previous = None
        elif self._active and token == self._active.token:
            self._finish(self._active, succeeded)

    def _finish(self, goal, succeeded):
        self._active = None
        if goal.state == 'canceling':
            return
        self.last = (goal.kind, goal.payload, succeeded)
        self._failed_kind = None if succeeded else goal.kind
        self._failed_at = self._now

    def clear_fault(self, now):
        """Operator resume: any unconfirmed goal is cancelled again first."""
        self.fault = None
        if self._active:
            self._cancel(now)
