import math

import pytest

from rc_tracking.fsm import Obs, State, TrackerFsm


def obs(t, d=3.0, **kw):
    """Robot at origin facing +x, target straight ahead at distance d."""
    base = dict(t=t, robot=(0.0, 0.0, 0.0), target=None if d is None else (d, 0.0), los=True)
    base.update(kw)
    return Obs(**base)


def tracking(d=3.0):
    f = TrackerFsm()
    f.update(obs(0, d, bearing=0.0))
    return f


def test_waits_without_target():
    r = TrackerFsm().update(obs(0, None))
    assert (r.state, r.action) == (State.WAIT, 'none')


def test_approach_then_track_when_visible():
    f = TrackerFsm()
    assert f.update(obs(0)).state == State.APPROACH
    r = f.update(obs(0.1, bearing=0.0))
    assert (r.state, r.action) == (State.TRACK, 'nav')
    assert f.update(obs(0.2)).state == State.APPROACH


def test_distance_hysteresis():
    f = tracking()
    assert f.update(obs(1, 1.6, bearing=0.0)).action == 'nav'
    assert f.update(obs(2, 1.5, bearing=0.0)).state == State.HOLD
    assert f.update(obs(3, 1.65, bearing=0.0)).action == 'none'
    assert f.update(obs(4, 1.7, bearing=0.0)).action == 'nav'


def test_hold_aligns_between_ten_and_five_degrees():
    f = tracking(1.5)
    assert f.update(obs(1, 1.5, bearing=math.radians(9))).action == 'none'
    r = f.update(obs(2, 1.5, bearing=math.radians(12)))
    assert (r.action, r.spin) == ('spin', pytest.approx(math.radians(12)))
    assert f.update(obs(3, 1.5, bearing=math.radians(7))).action == 'spin'
    assert f.update(obs(4, 1.5, bearing=math.radians(4))).action == 'none'


def test_lateral_motion_never_translates():
    f = tracking(1.5)
    for i in range(40):
        a = math.radians(30) * math.sin(i / 5)
        r = f.update(obs(1 + i / 10, target=(1.5 * math.cos(a), 1.5 * math.sin(a)), bearing=a))
        assert r.state == State.HOLD and r.action in ('none', 'spin')


def test_wall_between_at_standoff_keeps_moving():
    f = tracking(1.5)
    assert f.update(obs(1, 1.5, los=False)).action == 'nav'


def test_arrival_within_tolerance_holds():
    f = tracking()
    assert f.update(obs(1, 1.75, bearing=0.0, arrived=True)).state == State.HOLD
    assert f.update(obs(2, 1.75, bearing=0.0)).state == State.HOLD
    assert f.update(obs(3, 2.0, bearing=0.0)).action == 'nav'


def test_unseen_at_hold_turns_then_tries_two_viewpoints_then_stops():
    f = tracking()
    r = f.update(obs(1, target=(0.0, 1.5)))
    assert r.action == 'spin' and r.spin > 0
    t, starts, was_alt = 2.0, 0, False
    for _ in range(300):
        r = f.update(obs(t, 1.5, arrived=was_alt))
        starts += r.alternative and not was_alt
        was_alt = r.alternative
        t += 0.1
    assert starts == 2
    assert r.action == 'none' and r.state == State.HOLD


def test_loss_searches_then_stops_without_translation():
    f = tracking()
    seen = set()
    for i in range(100):
        r = f.update(obs(1 + i / 10, None, last_heading=0.5))
        assert r.action in ('none', 'spin')
        seen.add(r.state)
    assert seen == {State.SEARCH, State.LOST}
    assert (r.state, r.action) == (State.LOST, 'none')


def test_search_starts_towards_last_heading_and_sweeps_both_ways():
    f = tracking()
    assert f.update(obs(1, None, last_heading=0.5)).spin == pytest.approx(0.5)
    left = f.update(obs(2, None, last_heading=0.5, robot=(0, 0, 0.5))).spin
    right = f.update(obs(3, None, last_heading=0.5, robot=(0, 0, 0.5 + left))).spin
    assert left > 0 > right


def test_search_only_aligns_when_visible_without_range():
    f = tracking()
    r = f.update(obs(1, None, bearing=0.5))
    assert (r.state, r.action, r.spin) == (State.SEARCH, 'spin', pytest.approx(0.5))
    assert f.update(obs(2, None, bearing=0.0)).action == 'none'
    assert f.update(obs(30, None, bearing=0.0)).state == State.SEARCH


def test_recovers_from_search_and_lost():
    f = tracking()
    f.update(obs(1, None))
    assert f.update(obs(2)).state == State.APPROACH
    f.update(obs(3, None))
    assert f.update(obs(12, None)).state == State.LOST
    assert f.update(obs(13)).state == State.APPROACH


def test_conflict_stops_without_searching():
    r = tracking().update(obs(1, None, conflict=True))
    assert (r.state, r.action) == (State.HOLD, 'none')


def test_too_close_latches_until_resume():
    f = tracking()
    assert f.update(obs(1, 0.7)).state == State.SAFE_STOP
    assert f.update(obs(2, 3.0)).state == State.SAFE_STOP
    assert f.update(obs(3, 0.7, resume=True)).state == State.SAFE_STOP
    assert f.update(obs(4, 3.0, resume=True)).state == State.WAIT


def test_fault_latches_when_active_but_only_waits_at_startup():
    r = TrackerFsm().update(obs(0, None, fault='scan'))
    assert (r.state, r.action) == (State.WAIT, 'none')
    f = tracking()
    assert f.update(obs(1, fault='scan')).state == State.SAFE_STOP
    assert f.update(obs(2)).state == State.SAFE_STOP


def test_operator_stop_latches_in_any_state():
    f = TrackerFsm()
    assert f.update(obs(0, None, stop_request=True)).state == State.SAFE_STOP


def test_missing_pose_while_active_is_fault():
    assert tracking().update(obs(1, robot=None)).state == State.SAFE_STOP
