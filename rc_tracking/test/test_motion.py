from rc_tracking.motion import MotionExecutor


class Port:
    """Records what would be sent to Nav2."""

    def __init__(self):
        self.sent, self.cancelled = [], []

    def send(self, token, kind, payload):
        self.sent.append((token, kind, payload))

    def cancel(self, token):
        self.cancelled.append(token)


def running(kind='nav', payload=(1, 0, 0)):
    p = Port()
    e = MotionExecutor(p)
    e.request(kind, payload, 0.0)
    e.on_accepted(p.sent[-1][0], True)
    return p, e


def test_switch_waits_for_cancel_to_finish():
    p, e = running()
    e.request('spin', 0.3, 1.0)
    assert len(p.sent) == 1 and p.cancelled == [p.sent[0][0]]
    e.on_result(p.sent[0][0], False)
    e.request('spin', 0.3, 1.1)
    assert p.sent[-1][1:] == ('spin', 0.3)


def test_new_nav_goal_replaces_and_stale_result_is_ignored():
    p, e = running()
    old = p.sent[0][0]
    e.request('nav', (2, 0, 0), 1.0)
    new = p.sent[1][0]
    e.on_accepted(new, True)
    e.on_result(old, False)
    assert e.kind == 'nav' and e.last is None
    e.on_result(new, True)
    assert e.kind is None and e.last == ('nav', (2, 0, 0), True)


def test_same_goal_and_running_spin_not_resent():
    p, e = running()
    e.request('nav', (1, 0, 0), 1.0)
    assert len(p.sent) == 1
    p, e = running('spin', 0.3)
    e.request('spin', 0.2, 1.0)
    assert len(p.sent) == 1


def test_stop_while_pending_cancels_on_late_accept():
    p = Port()
    e = MotionExecutor(p)
    e.request('nav', (1, 0, 0), 0.0)
    e.stop(0.1)
    e.on_accepted(p.sent[0][0], True)
    assert p.cancelled.count(p.sent[0][0]) >= 1 and e.fault is None


def test_cancel_timeout_is_a_fault():
    p, e = running()
    e.stop(1.0)
    e.stop(2.0)
    assert e.fault is None
    e.stop(3.1)
    assert e.fault


def test_no_accept_response_is_a_fault_eventually():
    e = MotionExecutor(Port())
    for t in range(6):
        e.request('nav', (1, 0, 0), float(t))
    assert e.fault


def test_rejected_replacement_cancels_previous_goal():
    p, e = running()
    e.request('nav', (2, 0, 0), 1.0)
    e.on_accepted(p.sent[1][0], False)
    assert p.sent[0][0] in p.cancelled
    assert e.last == ('nav', (2, 0, 0), False)


def test_failure_backs_off_before_retry():
    p, e = running('spin', 0.3)
    e.on_result(p.sent[0][0], False)
    e.request('spin', 0.3, 0.5)
    assert len(p.sent) == 1
    e.request('spin', 0.3, 2.0)
    assert len(p.sent) == 2
