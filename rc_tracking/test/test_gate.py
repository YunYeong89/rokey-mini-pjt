import pytest

from rc_tracking.gate import Gate


def ready(**kw):
    g = Gate(max_vx=0.15, max_wz=1.0, **kw)
    g.heartbeat(0.0, True)
    g.scan(0.0, 1)
    return g


def test_closed_until_armed():
    g = ready()
    assert g.output(0.1, 0.1, 0.0) is None
    assert g.arm(0.1)[0]
    assert g.output(0.1, 0.1, 0.2) == (0.1, 0.2)


def test_dry_run_never_opens():
    g = ready(dry_run=True)
    assert not g.arm(0.1)[0]
    assert g.output(0.1, 0.1, 0.0) is None


def test_clamps_speed_and_reverse():
    g = ready()
    g.arm(0.1)
    assert g.output(0.1, 1.0, -5.0) == (0.15, -1.0)
    assert g.output(0.1, -0.1, 0.0) == (0.0, 0.0)
    assert g.output(0.1, float('nan'), 0.0) is None


@pytest.mark.parametrize('silent', ['heartbeat', 'scan'])
def test_silence_latches_and_does_not_restart(silent):
    g = ready()
    g.arm(0.1)
    if silent == 'scan':
        g.heartbeat(1.0, True)
    else:
        g.scan(1.0, 2)
    assert silent in g.check(1.0)
    g.heartbeat(1.1, True)
    g.scan(1.1, 3)
    assert g.output(1.1, 0.1, 0.0) is None
    assert g.arm(1.1)[0]


def test_repeated_scan_stamp_does_not_count_as_alive():
    g = ready()
    g.arm(0.1)
    g.heartbeat(1.0, True)
    g.scan(1.0, 1)
    assert g.check(1.0)


def test_unhealthy_heartbeat_closes_at_once():
    g = ready()
    g.arm(0.1)
    g.heartbeat(0.2, False)
    assert g.check(0.2)
    assert g.output(0.2, 0.1, 0.0) is None


def test_cannot_arm_with_missing_inputs():
    assert not Gate(max_vx=0.15, max_wz=1.0).arm(0.0)[0]
