from rc_tracking.target_filter import SourceSelector, TargetFilter


def make():
    return TargetFilter(max_age=0.5, max_speed=0.3, noise=0.2, reset_after=1.0)


def feed(f, start, xy=(1.0, 0.0), n=3, dt=0.1):
    for i in range(n):
        f.add(start + i * dt, xy, now=start + i * dt)
    return start + (n - 1) * dt


def test_needs_three_distinct_frames():
    f = make()
    f.add(1.0, (1, 0), now=1.0)
    f.add(1.0, (1, 0), now=1.1)
    f.add(1.0, (1, 0), now=1.2)
    assert f.get(1.2) is None
    f.add(1.1, (1, 0), now=1.2)
    f.add(1.2, (1, 0), now=1.2)
    assert f.get(1.2) == (1, 0)


def test_expires_by_capture_time():
    f = make()
    t = feed(f, 1.0)
    assert f.get(t + 0.4) is not None
    assert f.get(t + 0.6) is None


def test_old_and_future_messages_rejected():
    f = make()
    assert not f.add(1.0, (1, 0), now=2.0)
    assert not f.add(3.0, (1, 0), now=2.0)


def test_jump_rejected_but_slow_motion_accepted():
    f = make()
    t = feed(f, 1.0)
    assert not f.add(t + 0.1, (2.0, 0), now=t + 0.1)
    assert f.add(t + 0.2, (1.05, 0), now=t + 0.2)


def test_reinitialises_after_long_loss():
    f = make()
    t = feed(f, 1.0)
    later = t + 2.0
    f.add(later, (5, 5), now=later)
    assert f.get(later) is None
    feed(f, later + 0.1, (5, 5), n=2)
    assert f.get(later + 0.2) == (5, 5)


def test_moved_target_reacquired_after_reset_time():
    f = make()
    t = feed(f, 1.0)
    for i in range(1, 16):
        f.add(t + i * 0.1, (5, 5), now=t + i * 0.1)
    assert f.get(t + 1.5) == (5, 5)


def test_inconsistent_start_never_confirms():
    f = make()
    for i, x in enumerate((0, 3, 0, 3, 0, 3)):
        f.add(1 + i * 0.1, (x, 0), now=1 + i * 0.1)
    assert f.get(1.5) is None


def test_selector_prefers_smaller_error():
    s = SourceSelector({'external': 0.1, 'robot': 0.2}, max_disagreement=0.5, switch_count=3)
    assert s.select({'external': (1, 0), 'robot': (1.1, 0)}) == ('external', (1, 0), False)


def test_selector_falls_back_at_once_but_returns_after_debounce():
    # Filters only emit confirmed targets, so a dead source is replaced immediately.
    s = SourceSelector({'external': 0.1, 'robot': 0.2}, max_disagreement=0.5, switch_count=3)
    s.select({'external': (1, 0), 'robot': None})
    assert s.select({'external': None, 'robot': (1.1, 0)})[0] == 'robot'
    both = {'external': (1, 0), 'robot': (1.1, 0)}
    assert [s.select(both)[0] for _ in range(3)] == ['robot', 'robot', 'external']
    assert s.select({'external': None, 'robot': None}) == (None, None, False)


def test_selector_flags_conflict():
    s = SourceSelector({'external': 0.1, 'robot': 0.2}, max_disagreement=0.5, switch_count=3)
    name, xy, conflict = s.select({'external': (1, 0), 'robot': (2, 0)})
    assert conflict and xy is None
