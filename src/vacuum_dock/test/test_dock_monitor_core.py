"""DockMonitorCore (pure): common telemetry of any strategy from the action status and feedback. Requirements: 012-R72, R75, R77."""
from vacuum_dock.core.dependency_watch import DependencyError
from vacuum_dock.core.monitor_core import (ABORTED, CANCELED, EXECUTING, SUCCEEDED, DockMonitorCore)


def core(strategy='opennav'):
    logs = []
    return DockMonitorCore(strategy, logs.append), logs


def test_012_R72_goals_are_counted_once_by_id_and_by_outcome():
    c, _ = core()
    c.on_status('dock', {'a': EXECUTING})
    c.on_status('dock', {'a': EXECUTING})
    c.on_status('dock', {'a': SUCCEEDED, 'b': EXECUTING})
    c.on_status('dock', {'a': SUCCEEDED, 'b': ABORTED})
    t = c.telemetry(active=True)
    assert (t['goals_total'], t['goals_succeeded'], t['goals_failed']) == (2, 1, 1)


def test_012_R77_a_failed_goal_sets_the_error_fields_with_component_and_text():
    c, _ = core()
    c.on_status('dock', {'a': EXECUTING})
    c.on_status('dock', {'a': ABORTED})
    t = c.telemetry(active=True)
    assert t['last_error_code'] == 'GOAL_ABORTED' and t['last_error_component'] == 'docking_server'
    assert 'dock' in t['last_error_msg'] and t['strategy'] == 'opennav' and t['missing_dependency'] == ''


def test_012_R72_state_follows_feedback_and_the_undock_actions_are_counted_too():
    c, _ = core()
    c.on_status('undock', {'u': EXECUTING})
    c.on_feedback('dock', 3)
    t = c.telemetry(active=True)
    assert t['state'] == 3 and t['goals_total'] == 1 and t['active'] is True


def test_012_R75_every_goal_event_and_state_change_is_logged_once_with_its_reason():
    c, logs = core()
    c.on_status('dock', {'a': EXECUTING})
    c.on_feedback('dock', 1)
    c.on_feedback('dock', 1)
    c.on_feedback('dock', 3)
    c.on_status('dock', {'a': CANCELED})
    text = '\n'.join(logs)
    assert 'dock goal accepted' in text and text.count('feedback state 1') == 1 and 'feedback state 3' in text
    assert 'dock goal canceled' in text


def test_012_R75_a_node_that_goes_inactive_with_a_goal_running_is_logged():
    c, logs = core()
    c.on_status('dock', {'a': EXECUTING})
    c.on_deactivate()
    assert any('deactivated with a goal running' in line for line in logs)


def test_012_R75_R76_the_result_of_an_aborted_goal_names_the_code_the_message_and_the_duration():
    logs = []
    clock = [10.0]
    c = DockMonitorCore('opennav', logs.append, clock=lambda: clock[0], code_names={904: 'FAILED_TO_DETECT_DOCK'})
    c.on_status('dock', {'a': EXECUTING})
    clock[0] = 12.5
    c.on_status('dock', {'a': ABORTED})
    c.on_result('dock', 'a', 904, 'no detection')
    t = c.telemetry(active=True)
    assert t['last_error_code'] == 'FAILED_TO_DETECT_DOCK' and t['last_error_component'] == 'docking_server'
    assert '904' in t['last_error_msg'] and 'no detection' in t['last_error_msg']
    assert any('dock goal result' in line and 'FAILED_TO_DETECT_DOCK (904)' in line and '2.5 s' in line
               for line in logs)


def test_012_R75_a_successful_result_is_logged_and_sets_no_error():
    logs = []
    c = DockMonitorCore('opennav', logs.append, clock=lambda: 1.0)
    c.on_status('dock', {'a': SUCCEEDED})
    c.on_result('dock', 'a', 0, '')
    assert c.telemetry(True)['last_error_code'] == ''
    assert any('dock goal result: success (0)' in line for line in logs)


def test_012_R77_a_missing_dependency_fills_the_error_fields_and_clears_only_its_name_when_back():
    c, _ = core()
    c.on_dependency(DependencyError('beacon', 'NO_BEACON', 'NO_BEACON: dock_monitor: no message'))
    t = c.telemetry(True)
    assert (t['last_error_code'], t['missing_dependency']) == ('NO_BEACON', 'beacon')
    assert t['last_error_component'] == 'dock_monitor' and 'no message' in t['last_error_msg']
    c.on_dependency(None)
    t = c.telemetry(True)
    assert t['missing_dependency'] == '' and t['last_error_code'] == 'NO_BEACON'


def test_012_R76_an_aborted_goal_with_no_error_code_is_not_reported_as_success():
    logs = []
    c = DockMonitorCore('opennav', logs.append)
    c.on_status('dock', {'a': ABORTED})
    c.on_result('dock', 'a', 0, '')
    assert c.telemetry(True)['last_error_code'] == 'GOAL_ABORTED'
    assert not any('success' in line for line in logs)
    assert any('dock goal result: GOAL_ABORTED (0)' in line for line in logs)
