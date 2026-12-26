"""Tracking state machine: decides, never talks to ROS or Nav2."""

import math
from dataclasses import dataclass
from enum import Enum
from typing import Optional, Tuple

from rc_tracking.viewpoint import wrap


class State(Enum):
    WAIT = 'WAIT'
    APPROACH = 'APPROACH'
    TRACK = 'TRACK'
    HOLD = 'HOLD'
    SEARCH = 'SEARCH'
    LOST = 'LOST'
    SAFE_STOP = 'SAFE_STOP'


ACTIVE = (State.APPROACH, State.TRACK, State.HOLD, State.SEARCH)


@dataclass
class Obs:
    t: float                                  # monotonic seconds
    robot: Optional[Tuple[float, float, float]]
    target: Optional[Tuple[float, float]]     # confirmed and unexpired only
    los: bool = False                         # static map line of sight
    bearing: Optional[float] = None           # robot camera, left positive
    last_heading: Optional[float] = None      # map heading where it was last seen
    conflict: bool = False
    arrived: bool = False                     # last navigation goal succeeded
    nav_failed: bool = False
    fault: Optional[str] = None
    stop_request: bool = False
    resume: bool = False


@dataclass
class Decision:
    state: State
    action: str = 'none'                      # none | nav | spin; none means cancel
    spin: float = 0.0
    alternative: bool = False
    reason: str = ''


class TrackerFsm:
    def __init__(self, start=1.7, stop=1.5, near=0.8, align_start=math.radians(10),
                 align_stop=math.radians(5), max_spin=math.radians(45),
                 search_time=8.0, sweep=math.radians(35), unseen_time=3.0, max_alternatives=2):
        self.start, self.stop, self.near = start, stop, near
        self.align_start, self.align_stop, self.max_spin = align_start, align_stop, max_spin
        self.search_time, self.sweep = search_time, sweep
        self.unseen_time, self.max_alternatives = unseen_time, max_alternatives
        self.state = State.WAIT
        self._reset()

    def _reset(self):
        self.moving = self.aligning = self.arrived = False
        self.alternative, self.alternatives, self.unseen_since = False, 0, None

    def _go(self, state, action='none', spin=0.0, reason='', alternative=False):
        self.state = state
        return Decision(state, action, spin, alternative, reason)

    def _align(self, state, error, reason):
        self.aligning = abs(error) > (self.align_stop if self.aligning else self.align_start)
        if not self.aligning:
            return self._go(state, reason=reason)
        return self._go(state, 'spin', max(-self.max_spin, min(self.max_spin, error)), reason)

    def update(self, o):
        active = self.state in ACTIVE
        distance = math.dist(o.robot[:2], o.target) if o.robot and o.target else None
        fault = o.fault or ('로봇 위치 없음' if o.robot is None else None)
        critical = '정지 요청' if o.stop_request else None
        if distance is not None and distance <= self.near:
            critical = f'너무 가까움 {distance:.2f} m'

        if self.state == State.SAFE_STOP:
            if o.resume and not (critical or fault):
                self._reset()
                return self._go(State.WAIT, reason='운영자 재개')
            return self._go(State.SAFE_STOP, reason=critical or fault or '운영자 재개 대기')
        if critical or (fault and active):
            self._reset()
            return self._go(State.SAFE_STOP, reason=critical or fault)
        if fault:
            return self._go(self.state, reason=fault)
        if o.conflict and active:
            self.moving = False
            return self._go(State.HOLD, reason='두 위치 추정 불일치')
        if o.target is None:
            return self._no_target(o, active)
        return self._follow(o, distance)

    def _no_target(self, o, active):
        if not active:
            return self._go(self.state, reason='유효 위치 없음')
        if self.state != State.SEARCH:
            self._reset()
            self.search_since, self.step = o.t, 0
            base = o.robot[2] if o.last_heading is None else o.last_heading
            self.headings = [base, base + self.sweep, base - self.sweep]
        if o.bearing is not None:
            self.search_since = o.t
            return self._align(State.SEARCH, o.bearing, '거리 없음, 정렬만')
        if o.t - self.search_since > self.search_time:
            return self._go(State.LOST, reason='탐색 시간 초과')
        error = wrap(self.headings[self.step] - o.robot[2])
        if abs(error) < self.align_stop:
            self.step = (self.step + 1) % len(self.headings)
            error = wrap(self.headings[self.step] - o.robot[2])
        return self._go(State.SEARCH, 'spin',
                        max(-self.max_spin, min(self.max_spin, error)), '좌우 탐색')

    def _follow(self, o, distance):
        visible = o.bearing is not None
        if visible:
            self.alternatives, self.unseen_since = 0, None
        moving_state = State.TRACK if visible else State.APPROACH

        if self.alternative:
            if not (visible and o.los or o.arrived or o.nav_failed):
                return self._go(moving_state, 'nav', alternative=True, reason='대체 관측점')
            self.alternative = self.moving = False
            self.arrived = o.arrived
        elif self.moving and o.arrived and o.los:
            # Goal tolerance may leave the robot just outside the start distance.
            self.arrived, self.moving = True, False

        start = self.start + (0.15 if self.arrived else 0.0)
        self.moving = (not o.los or distance >= start
                       or self.moving and distance > self.stop)
        if self.moving:
            self.arrived = self.aligning = False
            self.unseen_since = None
            return self._go(moving_state, 'nav',
                            reason='거리' if o.los else '벽에 가려짐')

        if visible:
            return self._align(State.HOLD, o.bearing, '중앙 정렬')
        expected = wrap(math.atan2(o.target[1] - o.robot[1], o.target[0] - o.robot[0])
                        - o.robot[2])
        decision = self._align(State.HOLD, expected, '예상 방향 확인')
        if decision.action == 'spin':
            return decision
        if self.unseen_since is None:
            self.unseen_since = o.t
        if o.t - self.unseen_since < self.unseen_time:
            return decision
        if self.alternatives >= self.max_alternatives:
            return self._go(State.HOLD, reason='대체 관측점에서도 보이지 않음')
        self.alternatives += 1
        self.alternative, self.unseen_since = True, None
        return self._go(State.APPROACH, 'nav', alternative=True, reason='대체 관측점')
