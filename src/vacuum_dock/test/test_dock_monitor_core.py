"""DockMonitorCore (pure): common telemetry of any strategy from the action status and feedback. Requirements: 012-R72, R75, R77."""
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
