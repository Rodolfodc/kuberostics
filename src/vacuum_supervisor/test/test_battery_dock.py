"""Battery dock threshold (owner decision: no runtime patch of the IA368II BATTERY_LOW; the supervisor requests docking
itself through the dock-when-idle path). Extends 005-R30. Pure logic, no ROS."""
import math

import pytest

from vacuum_supervisor.submode_machine import (
    BATTERY_REARM_MARGIN, COVERING, NONE, SubmodeMachine, battery_fraction,
)

DOCK = ['request_dock', 'start_dock_timer']


class Log:
    def __init__(self):
        self.lines = []

    def __getattr__(self, level):
        return lambda msg: self.lines.append((level, msg))

    def text(self):
        return ' | '.join(m for _, m in self.lines)


def kinds(fx):
    return [e.kind for e in fx]


def covering(threshold=0.5, **kw):
    m = SubmodeMachine(battery_dock_threshold=threshold, **kw)
    m.on_mode('CLEANING')
    assert m.submode == COVERING
    return m


# ---- units (percentage field: 0..1 fraction in the pinned IA368II, 0..100 defensively)
@pytest.mark.parametrize('raw,expected', [(0.5, 0.5), (1.0, 1.0), (0.0, 0.0), (50.0, 0.5), (100.0, 1.0), (1.5, 0.015)])
def test_005_R30_battery_units_fraction_or_percent(raw, expected):
    assert battery_fraction(raw) == pytest.approx(expected)


@pytest.mark.parametrize('raw', [float('nan'), -0.1, 100.1, 1e9, None, float('inf')])
def test_005_R30_battery_invalid_values_are_ignored(raw):
    assert battery_fraction(raw) is None


# ---- trigger
def test_005_R30_below_the_threshold_while_covering_cancels_and_requests_docking_once():
    m = covering()
    fx = m.on_battery(0.49)
    assert kinds(fx) == ['cancel_actions', 'notify'] + DOCK
    assert fx[1].value[:2] == ('WARN', 'BATTERY_LOW_DOCK') and '0.49' in fx[1].value[2]
    assert m.submode == NONE and m.coverage_blocked
    assert m.snapshot()['battery_dock_requests'] == 1 and m.snapshot()['dock_requests'] == 1
    assert m.snapshot()['battery'] == pytest.approx(0.49)


def test_005_R30_exactly_at_the_threshold_requests():
    assert 'request_dock' in kinds(covering().on_battery(0.5))


def test_005_R30_above_the_threshold_does_nothing():
    m = covering()
    assert m.on_battery(0.51) == []
    assert m.submode == COVERING


def test_005_R30_percent_values_are_handled_like_fractions():
    assert 'request_dock' in kinds(covering().on_battery(40.0))
    assert covering().on_battery(60.0) == []


def test_005_R30_idle_in_cleaning_requests_without_cancel():
    m = SubmodeMachine(battery_dock_threshold=0.5)
    m.on_mode('CLEANING')
    m.on_cover_result(True)               # dock_when_idle already requested: nothing more from the battery
    assert m.on_battery(0.3) == []


def test_005_R30_disabled_with_zero():
    m = covering(threshold=0.0)
    assert m.on_battery(0.0) == []
    assert m.on_battery(0.01) == []


def test_005_R30_mode_not_cleaning_does_nothing_and_stays_armed():
    m = SubmodeMachine(battery_dock_threshold=0.5)
    for mode in ('IDLE', 'AUTODOCKING', 'CHARGING', 'CHARGED', ''):
        m.on_mode(mode)
        assert m.on_battery(0.2) == []
    m.on_mode('CLEANING')
    assert 'request_dock' in kinds(m.on_battery(0.2))


def test_005_R30_stop_lock_on_does_nothing_and_the_request_follows_the_reset():
    m = covering()
    m.on_stuck()
    m.locked = True
    assert m.on_battery(0.2) == []
    assert m.snapshot()['battery_dock_requests'] == 0


def test_005_R30_escaping_defers_the_request():
    m = covering()
    m.on_stuck()                           # ESCAPING, not locked
    assert m.on_battery(0.2) == []
    assert m.snapshot()['battery_dock_requests'] == 0


def test_005_R30_no_duplicate_with_dock_when_idle_in_the_same_episode():
    m = covering()
    m.on_cover_result(False)               # dock-when-idle requested first
    assert m.on_battery(0.2) == []
    assert m.snapshot()['dock_requests'] == 1 and m.snapshot()['battery_dock_requests'] == 0


def test_005_R30_dock_when_idle_after_a_battery_request_is_refused():
    m = covering()
    m.on_battery(0.2)
    assert m.on_cover_result(False) == []  # late result after the cancel: ignored, and no second request
    assert m.snapshot()['dock_requests'] == 1


# ---- hysteresis
def test_005_R30_one_request_per_episode_while_the_battery_keeps_reporting_low():
    m = covering()
    assert 'request_dock' in kinds(m.on_battery(0.49))
    for value in (0.49, 0.48, 0.2):
        assert m.on_battery(value) == []
    assert m.snapshot()['battery_dock_requests'] == 1


def test_005_R30_no_rerequest_while_docking_and_charging_then_rearmed_when_the_mode_leaves():
    m = covering()
    m.on_battery(0.49)
    for mode in ('AUTODOCKING', 'CHARGING'):
        m.on_mode(mode)
        assert m.on_battery(0.50 + 0.001) == []     # even above, but within the margin: still not re-armed
    m.on_mode('CLEANING')                           # left CHARGING: re-armed (battery restarted the cycle)
    assert m.on_battery(0.9) == []
    assert 'request_dock' in kinds(m.on_battery(0.45))
    assert m.snapshot()['battery_dock_requests'] == 2


def test_005_R30_rearmed_when_the_battery_rises_above_threshold_plus_margin():
    m = covering()
    m.on_battery(0.49)
    m.on_mode('AUTODOCKING')
    m.on_mode('CHARGING')
    assert m.on_battery(0.5 + BATTERY_REARM_MARGIN - 0.001) == []
    assert m.on_battery(0.5 + BATTERY_REARM_MARGIN + 0.001) == []   # re-arms here, no request above the threshold
    m.on_mode('CLEANING')
    assert 'request_dock' in kinds(m.on_battery(0.4))


def test_005_R30_not_rearmed_below_the_margin_if_the_mode_never_left_cleaning():
    m = covering()
    m.on_battery(0.49)                              # request lost: the mode stays CLEANING, dock timer resends
    assert m.on_battery(0.5 + BATTERY_REARM_MARGIN / 2) == []
    assert m.on_battery(0.3) == []
    assert m.snapshot()['battery_dock_requests'] == 1


def test_005_R30_resend_uses_the_same_bounded_dock_timer():
    m = covering()
    m.on_battery(0.3)
    assert kinds(m.on_dock_timeout()) == DOCK       # resend 2 of 3 (005-R30 / T520)
    assert m.snapshot()['dock_resends'] == 1


def test_005_R30_logs_the_transition_and_the_value():
    log = Log()
    m = covering(logger=log)
    m.on_battery(0.42)
    assert 'battery' in log.text() and '0.42' in log.text()


def test_005_R30_threshold_must_be_a_fraction():
    with pytest.raises(ValueError):
        SubmodeMachine(battery_dock_threshold=1.5)
    with pytest.raises(ValueError):
        SubmodeMachine(battery_dock_threshold=-0.1)
    with pytest.raises(ValueError):
        SubmodeMachine(battery_dock_threshold=math.nan)
