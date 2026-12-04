"""Supervisor DOCKING rows (spec 012, amendment A3): dock, retries, stale feedback, undock-first, notifications.
Pure logic, no ROS. Requirements: 012-R50 to R59, R79 and C13c, C25."""
import pytest

from vacuum_supervisor.dock_rows import silence_expected, undock_server_limit
from vacuum_supervisor.feedback_watchdog import FeedbackWatchdog
from vacuum_supervisor.submode_machine import (COVERING, DOCKING, ESCAPING, EXPLORING, NONE, SubmodeMachine,
                                               dock_error_name)


def kinds(fx):
    return [e.kind for e in fx]


def notes(fx):
    return [e.value for e in fx if e.kind == 'notify']


def machine(**kw):
    kw.setdefault('dock_goal_enabled', True)
    return SubmodeMachine(**kw)


def docking(**kw):
    m = machine(**kw)
    assert kinds(m.on_mode('AUTODOCKING')) == ['send_dock']
    assert m.submode == DOCKING
    return m


# ---------------------------------------------------------------- 012-R50: sending the DockRobot goal
def test_012_R50_autodocking_with_no_goal_publishes_docking_and_sends_the_goal():
    m = machine()
    assert kinds(m.on_mode('AUTODOCKING')) == ['send_dock']
    assert m.submode == DOCKING and 'DockRobot' in m.reason


def test_012_R50_the_mode_republished_every_0_2_s_does_not_send_a_second_goal():
    m = docking()
    for _ in range(3):
        assert m.on_mode('AUTODOCKING') == []
    assert m.snapshot()['dock_goals'] == 1


def test_012_R50_cover_room_is_cancelled_first_and_the_goal_sent_in_the_same_step():
    m = machine()
    m.on_mode('CLEANING')
    assert m.submode == COVERING
    assert kinds(m.on_mode('AUTODOCKING')) == ['cancel_actions', 'send_dock']
    assert m.submode == DOCKING


def test_012_R50_exploring_is_cancelled_like_covering():
    m = machine(explore_on_start=True)
    m.on_mode('CLEANING')
    assert m.submode == EXPLORING
    assert kinds(m.on_mode('AUTODOCKING')) == ['cancel_actions', 'send_dock']


def test_012_R50_no_goal_while_the_stop_lock_is_on_and_one_after_the_reset():
    m = machine()
    m.on_mode('CLEANING')
    m.on_stuck()
    m.on_escape_result(False)
    assert m.locked
    assert m.on_mode('AUTODOCKING') == [] and m.submode == 'ESCAPE_FAILED'
    assert 'send_dock' in kinds(m.reset())          # level-triggered: the reset in AUTODOCKING sends the goal


def test_012_R50_a_supervisor_activated_while_the_mode_is_already_autodocking_sends_the_goal():
    assert kinds(machine().on_mode('AUTODOCKING')) == ['send_dock']


# ---------------------------------------------------------------- 012-R51, R52: mode changes
def test_012_R51_charging_and_charged_do_not_cancel_the_dock_goal():
    m = docking()
    assert m.on_mode('CHARGING') == [] and m.submode == DOCKING
    assert m.on_mode('CHARGED') == [] and m.submode == DOCKING


@pytest.mark.parametrize('mode', ['CLEANING', 'IDLE', '', 'WHATEVER'])
def test_012_R52_a_user_start_or_unknown_mode_cancels_the_goal(mode):
    m = docking()
    fx = m.on_mode(mode)
    assert kinds(fx)[0] == 'cancel_dock'
    assert m.submode in (NONE, COVERING)            # CLEANING then covers as before (not docked)


def test_012_R52_cleaning_after_the_cancel_covers_as_before_when_the_robot_is_not_docked():
    m = docking()
    assert kinds(m.on_mode('CLEANING')) == ['cancel_dock', 'send_cover_room']


# ---------------------------------------------------------------- 012-R53: result, retries, DOCK_FAILED
def test_012_R53_success_notifies_docked_and_publishes_none_and_no_new_goal():
    m = docking()
    fx = m.on_dock_result(True, 0, '')
    assert notes(fx)[0][:2] == ('INFO', 'DOCKED') and m.submode == NONE and m.docked
    assert m.on_mode('AUTODOCKING') == []            # docked: no goal in AUTODOCKING


def test_012_R53_failure_with_attempts_left_waits_then_sends_a_new_goal():
    m = docking(dock_max_attempts=2, dock_retry_delay_s=3.0)
    fx = m.on_dock_result(False, 904, 'no dock detected')
    assert [(e.kind, e.value) for e in fx] == [('start_dock_retry', ('dock', 3.0))]
    assert m.submode == DOCKING
    assert kinds(m.on_dock_retry_due()) == ['send_dock'] and m.snapshot()['dock_goals'] == 2


def test_012_R53_attempts_exhausted_publishes_dock_failed_with_the_code_and_sends_no_more_goals():
    m = docking(dock_max_attempts=2)
    m.on_dock_result(False, 905, 'x')
    m.on_dock_retry_due()
    fx = m.on_dock_result(False, 906, 'did not charge')
    (severity, code, text), = notes(fx)
    assert (severity, code) == ('ERROR', 'DOCK_FAILED') and m.submode == NONE
    assert 'FAILED_TO_CHARGE' in text and '906' in text and 'attempt 2 of 2' in text and 'docking_server' in text
    assert m.on_mode('AUTODOCKING') == [] and m.on_mode('CHARGING') == []     # none in this episode
    m.on_mode('CLEANING')                                                    # the mode left the dock modes
    m.on_mode('AUTODOCKING')
    assert m.submode == DOCKING                                              # a new episode starts fresh


def test_012_R53_the_orchestrator_mode_is_never_published_or_changed_by_the_rows():
    m = docking()
    all_effects = m.on_dock_result(False, 905, '') + m.on_dock_retry_due() + m.on_dock_result(False, 905, '')
    assert not {'request_dock', 'lock_stop'} & set(kinds(all_effects))


def test_012_R53_unknown_error_codes_are_accepted_and_named():
    assert dock_error_name(904) == 'FAILED_TO_DETECT_DOCK' and dock_error_name(907) == 'TIMEOUT'
    assert dock_error_name(12345) == 'UNKNOWN_CODE_12345'
    m = docking(dock_max_attempts=1)
    (_, _, text), = notes(m.on_dock_result(False, 12345, ''))
    assert 'UNKNOWN_CODE_12345' in text


def test_012_R53_a_stale_result_after_a_cancel_is_ignored():
    m = docking()
    m.on_mode('CLEANING')
    assert m.on_dock_result(False, 905, '') == [] and m.on_dock_result(True, 0, '') == []
    assert not m.docked


def test_012_R53_the_attempt_counter_resets_when_the_mode_leaves_the_dock_modes():
    m = docking(dock_max_attempts=2)
    m.on_dock_result(False, 905, '')
    m.on_dock_retry_due()
    m.on_mode('IDLE')
    m.on_mode('AUTODOCKING')
    assert kinds(m.on_dock_result(False, 905, '')) == ['start_dock_retry']     # attempt 1 of the new episode


# ---------------------------------------------------------------- 012-R54: stuck
def test_012_R54_stuck_while_docking_cancels_and_escapes_then_resumes_with_a_new_goal():
    m = docking()
    assert kinds(m.on_stuck()) == ['cancel_dock', 'send_escape'] and m.submode == ESCAPING
    assert kinds(m.on_escape_result(True)) == ['send_dock'] and m.submode == DOCKING
    assert m.snapshot()['dock_goals'] == 2          # counted as an attempt


def test_012_R54_mode_flips_during_the_escape_do_not_cancel_it_while_in_the_dock_modes():
    m = docking()
    m.on_stuck()
    assert m.on_mode('CHARGING') == [] and m.submode == ESCAPING
    assert kinds(m.on_escape_result(True)) == ['send_dock']        # resume DOCKING in CHARGING too


def test_012_R54_an_escape_that_began_in_cleaning_resumes_docking_when_the_mode_became_autodocking():
    m = machine()
    m.on_mode('CLEANING')
    m.on_stuck()
    assert m.submode == ESCAPING
    assert m.on_mode('AUTODOCKING') == [] and m.submode == ESCAPING
    assert kinds(m.on_escape_result(True)) == ['send_dock'] and m.submode == DOCKING


def test_012_R54_the_escape_that_ends_after_the_mode_left_the_dock_modes_does_not_dock():
    m = docking()
    m.on_stuck()
    m.on_mode('IDLE')
    assert m.on_escape_result(True) == [] and m.submode == NONE


def test_012_R54_exhausted_attempts_at_the_resume_end_in_dock_failed():
    m = docking(dock_max_attempts=1)
    m.on_stuck()
    fx = m.on_escape_result(True)
    assert notes(fx)[0][:2] == ('ERROR', 'DOCK_FAILED') and 'send_dock' not in kinds(fx) and m.submode == NONE


# ---------------------------------------------------------------- 012-R55: stale feedback, server absent
def test_012_R55_stale_feedback_cancels_and_counts_one_failed_attempt():
    m = docking(dock_max_attempts=2)
    fx = m.on_dock_unavailable('FEEDBACK_STALE', 'no feedback or status for 10.0 s')
    assert kinds(fx) == ['cancel_dock', 'start_dock_retry']
    m.on_dock_retry_due()
    fx = m.on_dock_unavailable('DOCK_SERVER_ABSENT', 'action /myRobot/dock not available within 10.0 s')
    (severity, code, text), = notes(fx)
    assert (severity, code) == ('ERROR', 'DOCK_FAILED') and 'DOCK_SERVER_ABSENT' in text
    assert 'missing dependency docking_server' in text and 'attempt 2 of 2' in text and m.submode == NONE


# ---------------------------------------------------------------- 012-R56, R57
def test_012_R56_arrival_is_never_decided_by_the_supervisor():
    m = docking()
    m.on_mode('CHARGING')
    m.on_mode('CHARGED')
    assert m.submode == DOCKING and not m.docked


def test_012_R57_disabled_rows_behave_as_before():
    m = SubmodeMachine()
    assert m.on_mode('AUTODOCKING') == [] and m.submode == NONE
    m.on_mode('CLEANING')
    assert m.submode == COVERING
    assert kinds(m.on_mode('AUTODOCKING')) == ['cancel_actions'] and m.submode == NONE
    assert m.on_dock_result(True, 0, '') == [] and m.on_dock_retry_due() == []
    assert m.on_dock_unavailable('X', 'y') == []


# ---------------------------------------------------------------- 012-R58, R59: undock first
def docked(**kw):
    kw.setdefault('start_docked', True)
    return machine(**kw)


def test_012_R58_start_from_charged_while_docked_undocks_before_covering():
    m = docked()
    m.on_mode('CHARGED')
    fx = m.on_mode('CLEANING')
    assert kinds(fx) == ['send_undock'] and m.submode == DOCKING and 'undock' in m.reason
    assert m.on_mode('CLEANING') == []                          # republished: nothing new
    assert kinds(m.on_undock_result(True, 0, '')) == ['send_cover_room']
    assert m.submode == COVERING and not m.docked


def test_012_R58_the_undock_row_also_serves_a_charge_that_ends_in_cleaning_and_exploring():
    m = docked(explore_on_start=True)
    m.on_mode('CHARGING')
    assert kinds(m.on_mode('CLEANING')) == ['send_undock']
    assert kinds(m.on_undock_result(True, 0, '')) == ['send_explore'] and m.submode == EXPLORING


def test_012_R58_docked_flag_comes_from_the_dock_success_not_from_the_mode():
    m = docking()
    m.on_mode('CHARGING')                                       # the early flip: not docked yet
    assert not m.docked
    m.on_dock_result(True, 0, '')
    assert m.docked and kinds(m.on_mode('CLEANING')) == ['send_undock']


def test_012_R58_never_a_coverage_goal_while_docked():
    m = docked()
    for mode in ('CLEANING', 'CLEANING'):
        assert 'send_cover_room' not in kinds(m.on_mode(mode))


def test_012_R58_start_docked_defaults_to_false_so_old_behaviour_holds():
    assert kinds(machine().on_mode('CLEANING')) == ['send_cover_room']


def test_012_R59_failed_undock_is_retried_then_notifies_and_sends_no_coverage():
    m = docked(undock_max_attempts=2, undock_retry_delay_s=3.0)
    m.on_mode('CLEANING')
    assert [(e.kind, e.value) for e in m.on_undock_result(False, 905, 'blocked')] == [
        ('start_dock_retry', ('undock', 3.0))]
    assert kinds(m.on_dock_retry_due()) == ['send_undock']
    fx = m.on_undock_result(False, 905, 'blocked')
    (severity, code, text), = notes(fx)
    assert (severity, code) == ('ERROR', 'UNDOCK_FAILED') and 'attempt 2 of 2' in text and 'FAILED_TO_CONTROL' in text
    assert m.submode == NONE and m.docked and not m.locked
    assert 'send_cover_room' not in kinds(fx)
    assert m.on_mode('CLEANING') == []                          # no restart in the same episode
    m.on_mode('CHARGED')                                        # the next start begins fresh
    assert kinds(m.on_mode('CLEANING')) == ['send_undock']


def test_012_R59_stuck_while_undocking_is_a_failed_attempt_with_no_escape():
    m = docked(undock_max_attempts=2)
    m.on_mode('CLEANING')
    fx = m.on_stuck()
    assert kinds(fx) == ['cancel_dock', 'start_dock_retry'] and 'send_escape' not in kinds(fx)
    assert m.submode == DOCKING


def test_012_R59_no_answer_within_undock_timeout_is_a_failed_attempt():
    m = docked(undock_max_attempts=1)
    m.on_mode('CLEANING')
    fx = m.on_dock_unavailable('UNDOCK_TIMEOUT', 'no result within 60.0 s')
    assert notes(fx)[0][:2] == ('ERROR', 'UNDOCK_FAILED') and 'cancel_dock' in kinds(fx)


def test_012_R59_the_goal_is_cancelled_when_the_mode_leaves_cleaning():
    m = docked()
    m.on_mode('CLEANING')
    fx = m.on_mode('AUTODOCKING')
    assert kinds(fx)[0] == 'cancel_dock' and m.submode in (NONE, DOCKING)
    assert m.docked                                             # only an UndockRobot success ends docked (D-43)


def test_012_R59_a_late_undock_result_after_a_cancel_is_ignored():
    m = docked()
    m.on_mode('CLEANING')
    m.on_mode('IDLE')
    assert m.on_undock_result(True, 0, '') == []


def test_012_R59_an_unlocked_stop_lock_blocks_the_undock_like_it_blocks_coverage():
    m = docked()
    m.locked = True
    assert m.on_mode('CLEANING') == []


# ---------------------------------------------------------------- 012-R79, C25: explicit notification text
def test_012_R79_dock_failed_text_names_code_component_attempt_elapsed_and_missing_dependency():
    t = [100.0]
    m = docking(dock_max_attempts=1, clock=lambda: t[0])
    t[0] = 112.5
    (_, _, text), = notes(m.on_dock_unavailable('DOCK_SERVER_ABSENT', 'action /myRobot/dock not available'))
    for part in ('DOCK_SERVER_ABSENT', 'component docking_server', 'attempt 1 of 1', '12.5 s',
                 'missing dependency docking_server', 'action /myRobot/dock not available'):
        assert part in text


def test_012_R79_dock_request_notifications_carry_component_attempt_unanswered_and_elapsed():
    t = [0.0]
    m = SubmodeMachine(clock=lambda: t[0])
    m.on_mode('CLEANING')
    m.on_cover_result(True)
    for _ in range(2):
        t[0] += 30.0
        m.on_dock_timeout()
    t[0] += 30.0
    (_, _, text), = [n for n in notes(m.on_dock_timeout()) if n[1] == 'DOCK_REQUEST_FAILED']
    for part in ('behaviour_server', 'attempt 3', '3 consecutive unanswered', 'elapsed 90.0 s'):
        assert part in text
    (_, _, ok), = notes(m.on_mode('AUTODOCKING'))
    assert 'attempt 4' in ok and 'behaviour_server' in ok


# ---------------------------------------------------------------- 012-R55: phases without feedback by design
def test_012_R55_undock_and_the_staging_drive_are_silent_by_design_and_the_approach_is_not():
    assert silence_expected('undock', None)
    assert silence_expected('dock', 1)                          # NAV_TO_STAGING_POSE, published once
    assert not silence_expected('dock', None) and not silence_expected('dock', 3)


def test_012_R55_a_silent_phase_is_not_stale_but_a_vanished_server_still_is():
    watchdog = FeedbackWatchdog(10.0)
    watchdog.arm(0.0)
    assert watchdog.check(100.0, True, silence_expected=True) is None
    assert watchdog.check(109.0, True) is None                  # the window restarts when the phase ends
    assert watchdog.check(110.0, True) == 'feedback_stale'
    watchdog.arm(0.0)
    assert watchdog.check(1.0, False, silence_expected=True) == 'server_not_ready'


def test_012_R59_the_server_undock_limit_stays_below_the_supervisor_bound():
    assert undock_server_limit(660.0) == pytest.approx(594.0)


# ---------------------------------------------------------------- 012-R59: bounded undock with the mode republished
def test_012_R59_the_republished_cleaning_mode_does_not_reset_the_undock_attempts():
    m = docked(undock_max_attempts=2)
    assert kinds(m.on_mode('CLEANING')) == ['send_undock']
    assert kinds(m.on_undock_result(False, 905, 'blocked')) == ['start_dock_retry']
    for _ in range(5):                                          # behaviour_server publishes the mode at 5 Hz
        assert m.on_mode('CLEANING') == []
    assert kinds(m.on_dock_retry_due()) == ['send_undock']
    m.on_mode('CLEANING')
    fx = m.on_undock_result(False, 905, 'blocked')
    assert notes(fx)[0][:2] == ('ERROR', 'UNDOCK_FAILED') and 'attempt 2 of 2' in notes(fx)[0][2]
    for _ in range(5):
        assert m.on_mode('CLEANING') == []
    assert m.snapshot()['undock_goals'] == 2


# ---------------------------------------------------------------- 012-R58: an interrupted undock may be half way out
def interrupted(how):
    """An undock stopped by the battery rule, then the mode the request produces."""
    m = docked(undock_max_attempts=2)
    m.on_mode('CLEANING')
    how(m)
    fx = m.on_battery(0.4)
    assert 'request_dock' in kinds(fx)
    return m, m.on_mode('AUTODOCKING')


@pytest.mark.parametrize('how', [
    lambda m: None,                                                     # goal running
    lambda m: m.on_undock_result(False, 905, 'blocked'),                # waiting for the retry
    lambda m: (m.on_undock_result(False, 905, 'x'), m.on_dock_retry_due(),
               m.on_undock_result(False, 905, 'x')),                    # UNDOCK_FAILED
    lambda m: (m.on_dock_unavailable('UNDOCK_TIMEOUT', 'x'), m.on_dock_retry_due(),
               m.on_dock_unavailable('UNDOCK_TIMEOUT', 'x')),
], ids=['running', 'retry-wait', 'failed', 'timed-out'])
def test_012_R58_after_an_interrupted_or_failed_undock_the_robot_is_sent_back_to_the_dock(how):
    m, fx = interrupted(how)
    assert 'send_dock' in kinds(fx) and m.submode == DOCKING
    assert kinds(m.on_dock_result(True, 0, '')) == ['notify']
    assert m.docked
    assert kinds(m.on_mode('CLEANING')) == ['send_undock']      # and the next start undocks again


def test_012_R59_a_failed_undock_still_never_covers_from_the_dock():
    m = docked(undock_max_attempts=1)
    m.on_mode('CLEANING')
    m.on_undock_result(False, 905, 'blocked')
    m.on_mode('IDLE')
    assert kinds(m.on_mode('CLEANING')) == ['send_undock']      # docked stays true: undock again, no coverage


def test_012_R63_a_rejected_undock_goal_never_moved_so_no_dock_goal_follows():
    m = docked(undock_max_attempts=1)
    m.on_mode('CLEANING')
    m.on_undock_result(False, 1, 'goal rejected')
    assert 'send_dock' not in kinds(m.on_mode('AUTODOCKING'))


# ---------------------------------------------------------------- 012-R63: the return goal never plans from the pocket
def navigate(fx):
    """`navigate_to_staging_pose` of the dock goal among the effects."""
    value, = [e.value for e in fx if e.kind == 'send_dock']
    return value


def mode_cancelled(m):
    return m.on_mode('AUTODOCKING')                             # the mode leaves CLEANING during the undock


@pytest.mark.parametrize('how', [
    lambda m: (m.on_battery(0.4), m.on_mode('AUTODOCKING'))[1],
    mode_cancelled,
    lambda m: (m.on_undock_result(False, 905, 'x'), m.on_battery(0.4), m.on_mode('AUTODOCKING'))[2],
    lambda m: (m.on_undock_result(False, 905, 'x'), m.on_dock_retry_due(), m.on_undock_result(False, 905, 'x'),
               m.on_mode('AUTODOCKING'))[3],
], ids=['battery', 'mode', 'battery-in-retry-wait', 'undock-failed'])
def test_012_R63_the_dock_goal_after_an_unfinished_undock_does_not_navigate_and_neither_does_its_retry(how):
    m = docked(undock_max_attempts=2, dock_max_attempts=2)
    m.on_mode('CLEANING')
    assert navigate(how(m)) is False
    m.on_dock_result(False, 904, 'no detection')
    assert navigate(m.on_dock_retry_due()) is False
    m.on_dock_result(True, 0, '')
    m.on_mode('CLEANING')
    m.on_undock_result(True, 0, '')                             # out of the dock: the next return navigates again
    assert navigate(m.on_mode('AUTODOCKING')) is True


def test_012_R63_a_normal_dock_goal_navigates_to_the_staging_pose():
    assert navigate(machine().on_mode('AUTODOCKING')) is True


def test_012_R63_once_coverage_starts_the_robot_is_elsewhere_and_the_next_dock_navigates():
    m = docked()
    m.on_mode('CLEANING')
    m.on_mode('IDLE')                                           # cancelled undock: still docked (D-43)
    assert kinds(m.on_mode('CLEANING')) == ['send_undock']
    assert kinds(m.on_undock_result(True, 0, '')) == ['send_cover_room']
    assert navigate(m.on_mode('AUTODOCKING')) is True


# ---------------------------------------------------------------- 012-R63: `stop` seconds after `start`
# behaviour_server goes AUTODOCKING, CHARGING, CHARGED within about 2 s near the base, and the supervisor may only
# see the later modes: the robot must still be sent back to the dock.
def undocking(**kw):
    m = docked(**kw)
    m.on_mode('CHARGED')
    assert kinds(m.on_mode('CLEANING')) == ['send_undock']
    return m


@pytest.mark.parametrize('mode', ['CHARGING', 'CHARGED'])
@pytest.mark.parametrize('how', [
    lambda m: None,                                                     # goal running
    lambda m: m.on_undock_result(False, 905, 'blocked'),                # waiting for the retry
], ids=['running', 'retry-wait'])
def test_012_R63_an_undock_cancelled_by_a_charging_mode_sends_the_dock_goal(how, mode):
    m = undocking()
    how(m)
    fx = m.on_mode(mode)
    assert kinds(fx) == ['cancel_dock', 'send_dock'] and navigate(fx) is False and m.submode == DOCKING
    assert m.on_mode('CHARGED') == []                                   # the goal survives (012-R51)
    assert kinds(m.on_dock_result(True, 0, '')) == ['notify'] and m.docked
    assert m.on_mode('CHARGED') == []
    assert kinds(m.on_mode('CLEANING')) == ['send_undock']


@pytest.mark.parametrize('mode', ['CHARGING', 'CHARGED'])
@pytest.mark.parametrize('how', [
    lambda m: None,
    lambda m: m.on_undock_result(False, 905, 'blocked'),
], ids=['running', 'retry-wait'])
def test_012_R63_a_battery_interrupt_during_the_undock_docks_even_if_autodocking_is_never_seen(how, mode):
    m = undocking()
    how(m)
    assert 'request_dock' in kinds(m.on_battery(0.4)) and m.submode == NONE
    fx = m.on_mode(mode)
    assert navigate(fx) is False and m.submode == DOCKING
    assert m.on_mode(mode) == []


def test_012_R53_the_return_after_an_unfinished_undock_stays_bounded_in_the_charging_modes():
    m = undocking(dock_max_attempts=1)
    m.on_mode('CHARGING')
    assert notes(m.on_dock_result(False, 904, 'no detection'))[0][:2] == ('ERROR', 'DOCK_FAILED')
    for mode in ('CHARGING', 'CHARGED', 'CHARGED'):
        assert m.on_mode(mode) == []


def test_012_R63_no_dock_goal_in_the_charging_modes_without_an_unfinished_undock():
    for m in (machine(), docked()):
        assert m.on_mode('CHARGING') == [] and m.on_mode('CHARGED') == [] and m.submode == NONE


def test_012_R63_the_stop_lock_blocks_the_return_goal_in_the_charging_modes():
    m = undocking()
    m.locked = True
    assert 'send_dock' not in kinds(m.on_mode('CHARGED'))


# ---------------------------------------------------------------- 012-R58, R63, D-43: no entry into coverage while docked
def undock_failed(**kw):
    """Docked robot whose two undock attempts failed (UNDOCK_FAILED)."""
    m = undocking(undock_max_attempts=2, **kw)
    m.on_undock_result(False, 905, 'blocked')
    m.on_dock_retry_due()
    assert notes(m.on_undock_result(False, 905, 'blocked'))[0][:2] == ('ERROR', 'UNDOCK_FAILED')
    return m


NO_COVERAGE = {'send_cover_room', 'send_explore'}


@pytest.mark.parametrize('explore', [False, True], ids=['cover', 'explore'])
def test_012_R58_cleaning_that_cancels_the_return_goal_of_a_docked_robot_undocks_first(explore):
    m = undock_failed(explore_on_start=explore)
    assert kinds(m.on_mode('AUTODOCKING')) == ['send_dock']
    fx = m.on_mode('CLEANING')
    assert kinds(fx) == ['cancel_dock', 'send_undock'] and m.submode == DOCKING and m.docked
    assert kinds(m.on_undock_result(True, 0, '')) == ['send_explore' if explore else 'send_cover_room']


def test_012_R63_the_return_goal_stays_possible_after_cleaning_cancelled_it_in_a_docked_robot():
    m = undock_failed()
    m.on_mode('AUTODOCKING')
    m.on_mode('CLEANING')
    fx = m.on_mode('AUTODOCKING')                               # never only a cancel: the robot is not left to drain
    assert kinds(fx) == ['cancel_dock', 'send_dock'] and navigate(fx) is False


def escaping_from_the_return_goal(**kw):
    m = undock_failed(**kw)
    m.on_mode('AUTODOCKING')
    assert kinds(m.on_stuck()) == ['cancel_dock', 'send_escape']
    assert m.on_mode('CLEANING') == [] and m.submode == ESCAPING
    return m


@pytest.mark.parametrize('explore', [False, True], ids=['cover', 'explore'])
def test_012_R58_the_escape_resume_into_coverage_undocks_a_docked_robot(explore):
    m = escaping_from_the_return_goal(explore_on_start=explore)
    fx = m.on_escape_result(True)
    assert kinds(fx) == ['send_undock'] and m.submode == DOCKING
    assert not NO_COVERAGE & set(kinds(fx))


def test_012_R58_the_explore_result_never_covers_while_docked():
    m = machine(explore_on_start=True)
    m.on_mode('CLEANING')
    assert m.submode == EXPLORING
    m._dock.docked = True                                       # not reachable today: the guard is on every entry
    fx = m.on_explore_result(True)
    assert kinds(fx) == ['send_undock'] and m.submode == DOCKING


def test_012_R59_no_escape_for_a_stuck_event_while_idle_and_docked():
    m = docking()
    m.on_dock_result(True, 0, '')
    assert m.docked and m.submode == NONE and m.on_mode('AUTODOCKING') == []
    assert m.on_stuck() == [] and m.submode == NONE
    assert m.snapshot()['stuck_events'] == 0


@pytest.mark.parametrize('how', [
    lambda m: m.on_mode('IDLE'),                                        # mode cancel, goal running
    lambda m: (m.on_undock_result(False, 1, 'rejected'), m.on_mode('IDLE')),
    lambda m: m.on_battery(0.4),                                        # battery interrupt
], ids=['mode', 'retry-wait', 'battery'])
def test_012_R63_an_undock_cancelled_before_any_motion_keeps_the_robot_docked(how):
    """D-43: the supervisor cannot know that the robot moved (UndockRobot has no feedback), so only an UndockRobot
    success ends `docked`; the next start undocks again instead of planning from the pocket."""
    m = undocking()
    how(m)
    assert m.docked
    m.on_mode('IDLE')
    assert kinds(m.on_mode('CLEANING')) == ['send_undock']


# ---------------------------------------------------------------- 012-R80: leaving the pocket after the undock
def exiting(**kw):
    kw.setdefault('exit_pocket', True)
    m = docked(**kw)
    m.on_mode('CHARGED')
    assert kinds(m.on_mode('CLEANING')) == ['send_undock']
    return m


def test_012_R80_a_successful_undock_sends_the_pocket_exit_before_any_coverage_goal():
    m = exiting()
    assert kinds(m.on_undock_result(True, 0, '')) == ['send_pocket_exit']
    assert m.submode == DOCKING and not m.docked
    assert m.on_mode('CLEANING') == []                          # republished at 5 Hz: no second goal, no coverage yet


@pytest.mark.parametrize('success', [True, False])
def test_012_R80_the_exit_result_starts_coverage_whatever_its_outcome(success):
    m = exiting()
    m.on_undock_result(True, 0, '')
    assert kinds(m.on_exit_result(success, 'x')) == ['send_cover_room']
    assert m.submode == COVERING
    assert m.snapshot()['exit_goals'] == 1 and m.snapshot()['exit_failures'] == (0 if success else 1)


def test_012_R80_a_lost_exit_goal_is_cancelled_and_coverage_starts():
    m = exiting()
    m.on_undock_result(True, 0, '')
    assert kinds(m.on_dock_unavailable('FEEDBACK_STALE', 'silent')) == ['cancel_dock', 'send_cover_room']
    assert m.submode == COVERING


def test_012_R80_a_late_exit_result_after_a_cancel_is_ignored():
    m = exiting()
    m.on_undock_result(True, 0, '')
    assert 'cancel_dock' in kinds(m.on_mode('IDLE'))
    assert m.submode == NONE
    assert m.on_exit_result(True, '') == []


def test_012_R80_a_stuck_event_during_the_exit_starts_no_escape():
    m = exiting()
    m.on_undock_result(True, 0, '')
    assert m.on_stuck() == [] and m.submode == DOCKING


def test_012_R80_leaving_cleaning_during_the_exit_cancels_it_and_a_dock_request_is_served():
    m = exiting()
    m.on_undock_result(True, 0, '')
    fx = m.on_mode('AUTODOCKING')
    assert kinds(fx) == ['cancel_dock', 'send_dock'] and m.submode == DOCKING


def test_012_R80_without_the_exit_the_undock_result_starts_coverage_as_before():
    m = docked()
    m.on_mode('CHARGED')
    m.on_mode('CLEANING')
    assert kinds(m.on_undock_result(True, 0, '')) == ['send_cover_room']


# ---------------------------------------------------------------- 012-R82: backoff between undock attempts
def test_012_R82_failed_undock_waits_longer_before_each_further_attempt_then_notifies():
    m = docked(undock_max_attempts=4, undock_retry_delay_s=3.0, undock_retry_backoff=2.0)
    m.on_mode('CHARGED')
    m.on_mode('CLEANING')
    delays = []
    for _ in range(3):
        (retry,) = m.on_undock_result(False, 905, 'x')
        assert retry.kind == 'start_dock_retry'
        delays.append(retry.value[1])
        assert kinds(m.on_dock_retry_due()) == ['send_undock']
    assert delays == [3.0, 6.0, 12.0]
    fx = m.on_undock_result(False, 905, 'x')
    assert notes(fx)[0][1] == 'UNDOCK_FAILED' and m.snapshot()['undock_goals'] == 4 and m.submode == NONE


def test_012_R82_without_a_backoff_the_delay_stays_constant():
    m = docked(undock_max_attempts=3, undock_retry_delay_s=3.0)
    m.on_mode('CHARGED')
    m.on_mode('CLEANING')
    first = m.on_undock_result(False, 905, 'x')[0].value[1]
    m.on_dock_retry_due()
    assert m.on_undock_result(False, 905, 'x')[0].value[1] == first == 3.0
