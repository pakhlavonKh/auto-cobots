"""State-machine tests for the safety supervisor: e-stop latch, watchdog, protective stop."""

import math

import pytest

from autocobots_safety_layer.supervisor import (
    ESTOP, FAULT, LIMITED, OK, STOP, SafetySupervisor, WatchdogConfig)

CLEAR = []  # empty scan = nothing in range


def _ready(sup, t=0.0):
    sup.on_scan(CLEAR, t)
    sup.on_cmd(0.5, 0.2, t)


def test_fails_safe_before_first_scan():
    sup = SafetySupervisor()
    sup.on_cmd(0.5, 0.0, 0.0)
    d = sup.step(0.0)
    assert d.state == FAULT and d.is_stop and 'scan_timeout' in d.reasons


def test_passes_safe_command_through():
    sup = SafetySupervisor()
    _ready(sup)
    d = sup.step(0.05)
    assert d.state == OK and (d.linear, d.angular) == (0.5, 0.2)


def test_caps_unsafe_command():
    sup = SafetySupervisor()
    sup.on_scan(CLEAR, 0.0)
    sup.on_cmd(3.0, 0.0, 0.0)
    d = sup.step(0.0)
    assert d.state == LIMITED and d.linear == pytest.approx(0.8)


def test_command_watchdog_stops_stalled_upstream():
    sup = SafetySupervisor()
    _ready(sup)
    sup.on_scan(CLEAR, 0.6)
    d = sup.step(0.6)
    assert d.state == STOP and d.is_stop and d.reasons == ('cmd_timeout',)


def test_scan_watchdog_trips_and_recovers():
    sup = SafetySupervisor()
    _ready(sup)
    sup.on_cmd(0.5, 0.0, 0.55)
    d = sup.step(0.55)
    assert d.state == FAULT and d.is_stop
    sup.on_scan(CLEAR, 0.6)
    sup.on_cmd(0.5, 0.0, 0.6)
    assert sup.step(0.6).state == OK


def test_non_finite_command_is_rejected():
    sup = SafetySupervisor()
    _ready(sup)
    assert sup.on_cmd(math.nan, 0.0, 0.1) is False
    assert sup.step(0.1).is_stop
    assert sup.on_cmd(0.1, math.inf, 0.2) is False
    assert sup.step(0.2).is_stop


def test_estop_latches_until_released_and_reset():
    sup = SafetySupervisor()
    _ready(sup)
    sup.on_estop(True, 0.1)
    assert sup.step(0.1).state == ESTOP

    ok, _ = sup.reset(0.2)
    assert not ok and sup.step(0.2).state == ESTOP     # button still pressed

    sup.on_estop(False, 0.3)
    sup.on_cmd(0.5, 0.0, 0.3)
    sup.on_scan(CLEAR, 0.3)
    assert sup.step(0.3).state == ESTOP                # released is not enough: latch holds

    ok, _ = sup.reset(0.4)
    assert ok and sup.step(0.4).state == OK


def test_estop_beats_everything():
    sup = SafetySupervisor()
    sup.on_estop(True, 0.0)
    assert sup.step(10.0).state == ESTOP


def test_heartbeat_watchdog():
    sup = SafetySupervisor(watchdog=WatchdogConfig(heartbeats={'/risk_assessment': 0.5}))
    _ready(sup)
    d = sup.step(0.0)
    assert d.state == FAULT and 'heartbeat_timeout:/risk_assessment' in d.reasons
    sup.on_heartbeat('/risk_assessment', 0.0)
    assert sup.step(0.0).state == OK
    sup.on_scan(CLEAR, 0.6)
    sup.on_cmd(0.5, 0.0, 0.6)
    assert sup.step(0.6).state == FAULT


def test_proximity_stop_has_release_hysteresis():
    sup = SafetySupervisor()
    fp = sup.env.footprint
    sup.on_scan([(fp.front_x + 0.02, 0.0)], 0.0)
    sup.on_cmd(-0.2, 0.0, 0.0)
    assert sup.step(0.0).state == STOP

    sup.on_scan(CLEAR, 0.1)                 # person stepped away
    sup.on_cmd(-0.2, 0.0, 0.1)
    assert sup.step(0.1).is_stop            # still holding
    sup.on_scan(CLEAR, 0.55)
    sup.on_cmd(-0.2, 0.0, 0.55)
    assert sup.step(0.55).state == OK       # clear for >= 0.5 s


def test_watchdog_config_validation():
    with pytest.raises(ValueError):
        WatchdogConfig(scan_timeout=0.0)
    with pytest.raises(ValueError):
        WatchdogConfig(heartbeats={'/x': 0.0})


# ---------------------------------------------------------------- risk node (#45) input

from autocobots_safety_layer.envelope import EnvelopeConfig  # noqa: E402


def _risk_sup(**kw):
    from autocobots_safety_layer.supervisor import RiskLimits
    return SafetySupervisor(EnvelopeConfig(), WatchdogConfig(), RiskLimits(enabled=True, **kw))


def _open_space(sup, t, v=0.6, w=0.0):
    sup.on_scan([(20.0, 0.0)], t)
    sup.on_cmd(v, w, t)


def test_risk_disabled_by_default_ignores_risk():
    sup = SafetySupervisor()
    _open_space(sup, 0.0)
    sup.on_risk(4, 0.0)
    assert sup.step(0.05).linear == pytest.approx(0.6)


def test_risk_missing_is_fault_when_enabled():
    sup = _risk_sup()
    _open_space(sup, 0.0)
    d = sup.step(0.05)
    assert d.state == 'FAULT' and 'risk_timeout' in d.reasons and d.is_stop


def test_risk_stale_is_fault():
    sup = _risk_sup(timeout=0.5)
    _open_space(sup, 0.0)
    sup.on_risk(0, 0.0)
    _open_space(sup, 0.6)
    assert sup.step(0.6).state == 'FAULT'


@pytest.mark.parametrize('level,expected', [(0, 0.6), (1, 0.6), (2, 0.5), (3, 0.25)])
def test_risk_level_caps_speed(level, expected):
    sup = _risk_sup()
    _open_space(sup, 0.0)
    sup.on_risk(level, 0.0)
    d = sup.step(0.05)
    assert d.linear == pytest.approx(expected)
    assert (f'risk_level_{level}' in d.reasons) == (expected < 0.6)


def test_risk_cap_keeps_reverse_sign_and_rotation():
    sup = _risk_sup()
    sup.on_scan([(20.0, 0.0)], 0.0)
    sup.on_cmd(-0.4, 0.5, 0.0)
    sup.on_risk(3, 0.0)
    d = sup.step(0.05)
    assert d.linear == pytest.approx(-0.25) and d.angular == pytest.approx(0.5)


def test_risk_critical_and_unknown_level_stop():
    for level in (4, 7, -1):
        sup = _risk_sup()
        _open_space(sup, 0.0)
        sup.on_risk(level, 0.0)
        d = sup.step(0.05)
        assert d.state == 'STOP' and d.is_stop, level


def test_risk_never_speeds_up_envelope():
    sup = _risk_sup()
    sup.on_scan([(0.9, 0.0)], 0.0)          # obstacle ahead: envelope limits speed
    sup.on_cmd(0.8, 0.0, 0.0)
    sup.on_risk(0, 0.0)
    env_only = SafetySupervisor()
    env_only.on_scan([(0.9, 0.0)], 0.0)
    env_only.on_cmd(0.8, 0.0, 0.0)
    assert sup.step(0.05).linear == pytest.approx(env_only.step(0.05).linear)


def test_estop_beats_risk():
    sup = _risk_sup()
    _open_space(sup, 0.0)
    sup.on_risk(0, 0.0)
    sup.on_estop(True, 0.0)
    assert sup.step(0.05).state == 'ESTOP'


def test_risk_limits_validation():
    from autocobots_safety_layer.supervisor import RiskLimits
    with pytest.raises(ValueError):
        RiskLimits(timeout=0.0)
    with pytest.raises(ValueError):
        RiskLimits(stop_level=5)
    with pytest.raises(ValueError):
        RiskLimits(level_speed=(1.0, 1.0))
