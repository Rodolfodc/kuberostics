"""Bounded re-dock episodes after DOCK_FAILED (012-R84, R85, R86). Pure logic (SubmodeMachine with a fake clock), no ROS."""
import pytest

from vacuum_supervisor.slowdown import DOCK_WALL_CLOCK_PARAMS, scaled_dock_params
from vacuum_supervisor.submode_machine import DOCKING, ESCAPING, NONE, SubmodeMachine


class Log:
    def __init__(self):
        self.lines = []

    def __getattr__(self, level):
        return lambda msg: self.lines.append((level, msg))

    def text(self, level=None):
        return ' | '.join(m for lv, m in self.lines if level in (None, lv))


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def kinds(fx):
    return [e.kind for e in fx]


def notes(fx):
    return [e.value for e in fx if e.kind == 'notify']


def codes(fx):
    return [n[1] for n in notes(fx)]


def machine(**kw):
    kw.setdefault('dock_goal_enabled', True)
    kw.setdefault('dock_max_attempts', 1)
    kw.setdefault('dock_redock_cooldown_s', 60.0)
    kw.setdefault('dock_max_episodes', 3)
    kw.setdefault('clock', Clock())
    kw.setdefault('logger', Log())
    return SubmodeMachine(**kw)


def fail(m, code=905, message='collision'):
    return m.on_dock_result(False, code, message)


def start_value(fx):
    return next(e.value for e in fx if e.kind == 'start_redock')


def waiting(**kw):
    """AUTODOCKING, first episode failed: the cool-down is running. Returns (machine, token)."""
    m = machine(**kw)
    m.on_mode('AUTODOCKING')
    _, token = start_value(fail(m))
    return m, token


# ---------------------------------------------------------------- 012-R84: cool-down, then a new episode
def test_012_R84_after_dock_failed_the_wait_is_the_cooldown_then_a_new_episode_starts():
    m = machine()
    m.on_mode('AUTODOCKING')
    fx = fail(m)
    assert codes(fx) == ['DOCK_FAILED'] and notes(fx)[0][0] == 'ERROR'
    delay, token = start_value(fx)
    assert delay == 60.0 and m.submode == NONE
    assert ('warning', 'dock episode 1 of 3 failed: new episode in 60.0 s') in m._log.lines
    m._clock.t += 60.0
    fx = m.on_redock_due(token)
    assert kinds(fx) == ['send_dock'] and fx[0].value is True          # navigate to the staging pose (R84)
    assert m.submode == DOCKING
    assert ('info', 'dock episode 2 of 3: starting') in m._log.lines


def test_012_R84_the_new_episode_has_a_fresh_attempt_counter():
    m = machine(dock_max_attempts=2)
    m.on_mode('AUTODOCKING')
    fail(m)                                                    # attempt 1 of 2: goal retry
    m.on_dock_retry_due()
    _, token = start_value(fail(m))                            # attempt 2 of 2 failed: episode over
    assert m.snapshot()['dock_attempts'] == 2
    m.on_redock_due(token)
    assert m.snapshot()['dock_attempts'] == 1 and 'attempt 1 of 2' in m.reason
    assert m.snapshot()['dock_episode'] == 2


def test_012_R84_dock_failed_is_published_in_every_episode():
    m = machine(dock_max_episodes=3)
    m.on_mode('AUTODOCKING')
    seen = []
    for _ in range(3):
        fx = fail(m)
        seen.append(codes(fx)[0])
        if any(e.kind == 'start_redock' for e in fx):
            m.on_redock_due(start_value(fx)[1])
    assert seen == ['DOCK_FAILED'] * 3


def test_012_R84_the_wait_is_not_over_before_its_timer_and_a_stale_token_is_ignored():
    m, token = waiting()
    assert m.on_redock_due(token + 1) == [] and m.snapshot()['dock_redock_in_s'] > 0
    m, token = waiting()
    m.on_mode('CLEANING')                                      # the wait is cancelled
    assert m.on_redock_due(token) == []


def test_012_R84_slowdown_scales_the_cooldown_like_the_other_dock_waits():
    assert DOCK_WALL_CLOCK_PARAMS['dock_redock_cooldown_s'] == 60.0
    assert scaled_dock_params(2.0)['dock_redock_cooldown_s'] == 120.0
    assert 'dock_redock_cooldown_s' not in scaled_dock_params(1.0)
    m = machine(dock_redock_cooldown_s=scaled_dock_params(2.0)['dock_redock_cooldown_s'])
    m.on_mode('AUTODOCKING')
    assert start_value(fail(m))[0] == 120.0
    assert 'new episode in 120.0 s' in m._log.text('warning')


@pytest.mark.parametrize('mode', ['CLEANING', ''])
def test_012_R84_a_mode_outside_the_dock_modes_cancels_the_wait_and_consumes_no_episode(mode):
    m, token = waiting()
    m.on_mode(mode)
    assert f'redock cancelled: mode {mode or "<empty>"}' in m._log.text('info')
    assert m.snapshot()['dock_episode'] == 0 and m.snapshot()['dock_redock_in_s'] == 0
    m.on_mode('AUTODOCKING')                                   # a new run: episode 1, not 2
    assert m.snapshot()['dock_episode'] == 1


def test_012_R84_the_stop_lock_cancels_the_wait():
    m, token = waiting()
    m._fail('escape failed')                                   # the only way the lock turns on
    assert 'redock cancelled: stop lock' in m._log.text('info')
    assert m.on_redock_due(token) == [] and m.snapshot()['dock_redock_in_s'] == 0


def test_012_R84_a_stuck_event_takes_the_submode_and_cancels_the_wait_without_consuming_an_episode():
    m, token = waiting()
    assert m.on_stuck() and m.submode == ESCAPING
    assert 'redock cancelled: ' in m._log.text('info')
    assert m.on_redock_due(token) == []
    assert m.snapshot()['dock_episode'] == 1


def test_012_R84_charging_and_charged_do_not_cancel_the_wait():
    m, token = waiting()
    for mode in ('CHARGING', 'CHARGED'):
        m.on_mode(mode)
        assert 'redock cancelled' not in m._log.text()
        assert m.snapshot()['dock_redock_in_s'] == 60.0
    m.on_mode('AUTODOCKING')
    m._clock.t += 60.0
    assert kinds(m.on_redock_due(token)) == ['send_dock']


def test_012_R84_charging_at_the_end_of_the_wait_starts_no_goal_and_autodocking_resumes_it_by_r50():
    m, token = waiting()
    m.on_mode('CHARGING')
    m._clock.t += 60.0
    assert m.on_redock_due(token) == []
    assert 'redock cancelled: mode CHARGING' in m._log.text('info')
    assert kinds(m.on_mode('AUTODOCKING')) == ['send_dock']
    assert m.snapshot()['dock_episode'] == 2


def test_012_R84_a_cancelled_wait_lets_autodocking_resume_by_r50_as_the_next_episode():
    m, token = waiting()
    m.on_stuck()
    assert m.on_escape_result(True) == [] and m.submode == NONE
    assert kinds(m.on_mode('AUTODOCKING')) == ['send_dock']     # level-triggered, no second cool-down
    assert m.snapshot()['dock_episode'] == 2 and m.snapshot()['dock_redock_in_s'] == 0


def test_012_R84_an_undock_failure_starts_no_cooldown():
    m = machine(start_docked=True, undock_max_attempts=1)
    m.on_mode('CLEANING')
    fx = m.on_undock_result(False, 905, 'collision')
    assert codes(fx) == ['UNDOCK_FAILED'] and 'start_redock' not in kinds(fx)
    assert m.snapshot()['dock_episode'] == 0


# ---------------------------------------------------------------- 012-R85: the bound and the safe state
def test_012_R85_after_the_last_episode_the_stop_lock_goes_on_and_dock_gave_up_is_published_at_once():
    m = machine(dock_max_episodes=3)
    m.on_mode('AUTODOCKING')
    for n in (1, 2):
        m.on_redock_due(start_value(fail(m))[1])
        assert m.snapshot()['dock_episode'] == n + 1
    m._clock.t += 5.0
    fx = fail(m)                                                # episode 3 of 3: no cool-down
    assert 'start_redock' not in kinds(fx)
    assert codes(fx) == ['DOCK_FAILED', 'DOCK_GAVE_UP']
    assert ('lock_stop', True) in [(e.kind, e.value) for e in fx] and m.locked
    severity, code, text = notes(fx)[1]
    assert severity == 'ERROR'
    assert '3 episodes' in text and '3 attempts' in text and '905 FAILED_TO_CONTROL' in text
    assert 'component docking_server' in text and 'elapsed 5.0 s' in text
    assert m.submode == NONE and m.mode == 'AUTODOCKING'
    assert m.snapshot()['dock_gave_up'] is True
    assert 'error' in [lv for lv, msg in m._log.lines if 'DOCK_GAVE_UP' in msg or 'gave up' in msg]


def test_012_R85_no_goal_after_the_safe_state_even_with_the_mode_republished_at_5_hz():
    m = machine(dock_max_episodes=1)
    m.on_mode('AUTODOCKING')
    fail(m)
    for _ in range(50):
        assert m.on_mode('AUTODOCKING') == []
    assert m.snapshot()['dock_goals'] == 1


def test_012_R85_the_reset_zeroes_the_count_and_a_new_run_starts_by_r50():
    m = machine(dock_max_episodes=2)
    m.on_mode('AUTODOCKING')
    m.on_redock_due(start_value(fail(m))[1])
    fail(m)
    assert m.locked
    fx = m.reset()
    assert ('lock_stop', False) in [(e.kind, e.value) for e in fx] and 'send_dock' in kinds(fx)
    snap = m.snapshot()
    assert snap['dock_episode'] == 1 and snap['dock_gave_up'] is False and not m.locked
    assert m.on_redock_due(0) == []


def test_012_R85_the_reset_outside_the_dock_modes_starts_no_goal():
    m = machine(dock_max_episodes=1)
    m.on_mode('AUTODOCKING')
    fail(m)
    m.on_mode('CLEANING')
    fx = m.reset()
    assert 'send_dock' not in kinds(fx) and m.snapshot()['dock_gave_up'] is False


def test_012_R85_the_count_is_zeroed_when_the_mode_leaves_the_dock_modes():
    m = machine()
    m.on_mode('AUTODOCKING')
    m.on_redock_due(start_value(fail(m))[1])
    assert m.snapshot()['dock_episode'] == 2
    m.on_mode('CLEANING')
    assert m.snapshot()['dock_episode'] == 0
    m.on_mode('AUTODOCKING')
    assert m.snapshot()['dock_episode'] == 1


def test_012_R85_the_count_is_zeroed_by_a_dock_success():
    m = machine()
    m.on_mode('AUTODOCKING')
    m.on_redock_due(start_value(fail(m))[1])
    fx = m.on_dock_result(True, 0, '')
    assert codes(fx) == ['DOCKED'] and m.snapshot()['dock_episode'] == 0 and m.docked


def test_012_R85_one_episode_only_gives_up_at_the_first_failure():
    m = machine(dock_max_episodes=1)
    m.on_mode('AUTODOCKING')
    fx = fail(m)
    assert codes(fx) == ['DOCK_FAILED', 'DOCK_GAVE_UP'] and 'start_redock' not in kinds(fx) and m.locked


def test_012_R85_fewer_than_one_episode_is_refused():
    with pytest.raises(ValueError, match='dock_max_episodes'):
        machine(dock_max_episodes=0)


def test_012_R57_with_dock_goals_disabled_nothing_changes():
    m = machine(dock_goal_enabled=False)
    for _ in range(3):
        assert m.on_mode('AUTODOCKING') == []
    assert m.on_dock_result(False, 905, 'x') == [] and not m.locked
    assert m.snapshot()['dock_episode'] == 0 and m.snapshot()['dock_gave_up'] is False


def test_012_R85_the_cancelled_wait_never_beats_the_bound():
    """Cancel and resume as often as wanted: the episode count still ends in the safe state."""
    m = machine(dock_max_episodes=2)
    m.on_mode('AUTODOCKING')
    fail(m)
    m.on_stuck()
    m.on_escape_result(True)
    assert kinds(m.on_mode('AUTODOCKING')) == ['send_dock']     # episode 2
    assert 'DOCK_GAVE_UP' in codes(fail(m))


# ---------------------------------------------------------------- 012-R86: logs and telemetry
def test_012_R86_the_snapshot_carries_the_episode_keys():
    m = machine()
    snap = m.snapshot()
    assert (snap['dock_episode'], snap['dock_episodes_max'], snap['dock_redock_in_s'], snap['dock_gave_up']) == (
        0, 3, 0, False)
    m.on_mode('AUTODOCKING')
    assert m.snapshot()['dock_episode'] == 1
    fail(m)
    m._clock.t += 15.0
    snap = m.snapshot()
    assert snap['dock_redock_in_s'] == pytest.approx(45.0) and snap['dock_episode'] == 1


def test_012_R86_every_start_end_cancel_and_the_safe_state_are_logged_with_the_right_level():
    m, token = waiting()
    m._clock.t += 60.0
    m.on_redock_due(token)
    levels = dict((msg, lv) for lv, msg in m._log.lines)
    assert levels['dock episode 1 of 3 failed: new episode in 60.0 s'] == 'warning'
    assert levels['dock episode 2 of 3: starting'] == 'info'
    m, _ = waiting()
    m.on_mode('CLEANING')
    assert any(lv == 'info' and msg.startswith('redock cancelled: ') for lv, msg in m._log.lines)


def test_012_R86_the_safe_state_is_logged_at_error_with_the_episode_count():
    m = machine(dock_max_episodes=1)
    m.on_mode('AUTODOCKING')
    fail(m)
    assert any(lv == 'error' and 'episode 1 of 1' in msg and 'safe state' in msg for lv, msg in m._log.lines)


# ---------------------------------------------------------------- Art. VI
def test_012_R85_art_vi_the_supervisor_publishes_motion_only_through_its_own_lock_topic():
    import pathlib
    import vacuum_supervisor
    sources = ''.join(p.read_text() for p in pathlib.Path(vacuum_supervisor.__file__).parent.glob('*.py'))
    assert sources.count('/myRobot/mux/') == 1 and "'/myRobot/mux/lock_stop'" in sources
    assert 'geometry_msgs' not in sources and 'Twist' not in sources
