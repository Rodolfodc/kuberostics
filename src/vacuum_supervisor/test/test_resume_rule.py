"""Resume after a battery-initiated dock (005-R40): the pure rule and its place in the SubmodeMachine. No ROS."""
import pytest

from vacuum_supervisor.resume_rule import IDLE, WAITING, ResumeAfterBatteryDock
from vacuum_supervisor.submode_machine import COVERING, EXPLORING, SubmodeMachine


def kinds(fx):
    return [e.kind for e in fx]


def test_005_R40_the_rule_asks_for_one_start_when_the_mode_reaches_charged():
    rule = ResumeAfterBatteryDock()
    rule.arm()
    assert [rule.on_mode(m, False) for m in ('AUTODOCKING', 'CHARGING')] == [[], []] and rule.state == WAITING
    assert rule.on_mode('CHARGED', False) == ['request_resume'] and rule.state == IDLE
    assert rule.on_mode('CHARGED', False) == []                                  # the mode is republished: only once


def test_005_R40_a_locked_robot_is_not_resumed():
    rule = ResumeAfterBatteryDock()
    rule.arm()
    assert rule.on_mode('CHARGED', True) == [] and rule.state == IDLE


@pytest.mark.parametrize('modes', [['IDLE'], ['AUTODOCKING', 'CLEANING']])
def test_005_R40_the_rule_is_cancelled_when_someone_else_decides(modes):
    rule = ResumeAfterBatteryDock()
    rule.arm()
    for mode in modes:
        rule.on_mode(mode, False)
    assert rule.state == IDLE and rule.on_mode('CHARGED', False) == []


def test_005_R40_cleaning_before_any_docking_mode_keeps_waiting_for_the_dock_request():
    rule = ResumeAfterBatteryDock()
    rule.arm()
    assert rule.on_mode('CLEANING', False) == [] and rule.state == WAITING


def test_005_R40_a_disabled_rule_never_arms():
    rule = ResumeAfterBatteryDock(enabled=False)
    rule.arm()
    assert rule.state == IDLE and rule.on_mode('CHARGED', False) == []


def battery_dock(**kw):
    kw.setdefault('resume_after_battery_dock', True)
    kw.setdefault('battery_dock_threshold', 0.5)
    m = SubmodeMachine(**kw)
    m.on_mode('CLEANING')
    return m


@pytest.mark.parametrize('explore, submode', [(False, COVERING), (True, EXPLORING)])
def test_005_R40_battery_dock_then_charged_requests_the_resume_and_the_rows_restart_the_mission(explore, submode):
    m = battery_dock(explore_on_start=explore)
    assert m.submode == submode
    assert 'request_dock' in kinds(m.on_battery(0.45))
    for mode in ('AUTODOCKING', 'CHARGING'):
        assert 'request_resume' not in kinds(m.on_mode(mode))
    assert kinds(m.on_mode('CHARGED')).count('request_resume') == 1
    assert 'request_resume' not in kinds(m.on_mode('CHARGED'))
    assert kinds(m.on_mode('CLEANING')) == [('send_explore' if explore else 'send_cover_room')]     # the user-style start
    assert m.submode == submode


def test_005_R40_a_dock_after_finished_coverage_is_not_resumed():
    m = battery_dock()
    m.on_cover_result(True)                                        # dock-when-idle, not the battery rule
    for mode in ('AUTODOCKING', 'CHARGING', 'CHARGED'):
        assert 'request_resume' not in kinds(m.on_mode(mode))


def test_005_R40_without_the_flag_the_machine_does_not_resume():
    m = battery_dock(resume_after_battery_dock=False)
    m.on_battery(0.45)
    assert all('request_resume' not in kinds(m.on_mode(x)) for x in ('AUTODOCKING', 'CHARGING', 'CHARGED'))
