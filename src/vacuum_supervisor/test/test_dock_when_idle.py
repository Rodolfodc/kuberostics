"""Dock-when-idle rule (project owner decision 2026-11-29, extends 005-R30): an idle robot off the charger
still drains the battery, so with no goal running, mode CLEANING and no stop lock it asks for AUTODOCKING,
once per idle episode. Pure logic, no ROS."""
from vacuum_supervisor.submode_machine import (
    COVERING, ESCAPE_FAILED, EXPLORING, NONE, Effect, SubmodeMachine,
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


def covering(**kw):
    m = SubmodeMachine(**kw)
    m.on_mode('CLEANING')
    assert m.submode == COVERING
    return m


def test_dock_when_idle_defaults_to_on():
    assert SubmodeMachine().dock_after_coverage is True


def test_005_R30_dock_when_idle_cover_room_success_docks():
    m = covering()
    assert kinds(m.on_cover_result(True)) == ['notify'] + DOCK
    assert m.submode == NONE


def test_005_R30_dock_when_idle_cover_room_failure_docks():
    m = covering()
    assert kinds(m.on_cover_result(False)) == ['notify'] + DOCK


def test_005_R30_dock_when_idle_exploration_finished_then_cover_room_ends_and_docks():
    m = SubmodeMachine(explore_on_start=True)
    m.on_mode('CLEANING')
    assert m.submode == EXPLORING
    assert kinds(m.on_explore_result(True)) == ['send_cover_room']    # no dock while a goal is still to run
    assert kinds(m.on_cover_result(False)) == ['notify'] + DOCK       # no room left to clean: cover_room ends


def test_005_R30_dock_when_idle_escape_ended_robot_movable_docks_after_reset():
    m = covering()
    m.on_stuck()
    m.on_escape_result(False)
    assert m.submode == ESCAPE_FAILED and m.locked
    fx = m.reset()
    assert kinds(fx) == ['lock_stop'] + DOCK


def test_005_R30_dock_when_idle_escape_success_resumes_coverage_without_docking():
    m = covering()
    m.on_stuck()
    assert kinds(m.on_escape_result(True)) == ['send_cover_room']


def test_005_R30_dock_when_idle_not_while_stop_lock_is_on():
    m = covering()
    m.on_stuck()
    m.on_escape_result(False)
    log = Log()
    m._log = log
    assert m._dock_when_idle('test') == []
    assert 'stop lock is on' in log.text()
    # a late cover_room result while locked (submode ESCAPE_FAILED) is ignored, no request
    assert m.on_cover_result(False) == []


def test_005_R30_dock_when_idle_not_while_a_goal_is_running():
    m = covering()
    log = Log()
    m._log = log
    assert m._dock_when_idle('test') == []
    assert 'goal is running' in log.text()
    assert m.on_cover_result(True) != []   # sanity: the goal then ends and the request is sent


def test_005_R30_dock_when_idle_not_when_mode_is_not_cleaning():
    for mode in ('AUTODOCKING', 'CHARGING', 'CHARGED', 'IDLE'):
        m = SubmodeMachine()
        m.on_mode(mode)
        log = Log()
        m._log = log
        assert m._dock_when_idle('test') == [], mode
        assert 'not CLEANING' in log.text()


def test_005_R30_dock_when_idle_reset_in_other_mode_only_releases_the_lock():
    m = covering()
    m.on_stuck()
    m.on_escape_result(False)
    m.on_mode('AUTODOCKING')
    assert kinds(m.reset()) == ['lock_stop']


def test_005_R30_dock_when_idle_request_is_sent_once_per_idle_episode():
    m = covering()
    m.on_cover_result(True)
    log = Log()
    m._log = log
    for _ in range(5):                          # mode republished every 0.2 s while the dock request is pending
        assert m.on_mode('CLEANING') == []
    assert m._dock_when_idle('test') == []
    assert 'already requested' in log.text()
    assert m.snapshot()['dock_requests'] == 1
    m.on_mode('AUTODOCKING')                    # docking started: nothing more to send
    assert m.on_mode('AUTODOCKING') == []
    assert m.snapshot()['dock_requests'] == 1


def test_005_R30_dock_when_idle_new_episode_after_leaving_cleaning():
    m = covering()
    m.on_cover_result(True)
    m.on_mode('CHARGED')
    assert m.on_mode('CLEANING') == [Effect('send_cover_room')]
    assert kinds(m.on_cover_result(True)) == ['notify'] + DOCK
    assert m.snapshot()['dock_requests'] == 2


def episode():
    m = covering()
    m.on_cover_result(True)
    return m


def test_005_R30_dock_resend_lost_request_is_recovered_on_the_resend():
    m = episode()
    assert kinds(m.on_dock_timeout()) == DOCK              # attempt 2
    fx = m.on_mode('AUTODOCKING')                          # the resend worked
    assert kinds(fx) == ['cancel_dock_timer']
    assert m.on_dock_timeout() == []                       # late timer: nothing more
    assert m.snapshot()['dock_requests'] == 2
    assert m.snapshot()['dock_resends'] == 1


def test_005_R30_dock_resend_gives_up_after_three_attempts_with_error():
    log = Log()
    m = covering(logger=log)
    m.on_cover_result(True)
    assert kinds(m.on_dock_timeout()) == DOCK              # attempt 2
    assert kinds(m.on_dock_timeout()) == DOCK              # attempt 3
    assert m.on_dock_timeout() == [Effect('notify', ('ERROR', 'DOCK_REQUEST_FAILED'))]
    assert m.on_dock_timeout() == []                       # given up: no more
    assert m.on_mode('CLEANING') == []                     # and no new cover_room in this episode
    snap = m.snapshot()
    assert snap['dock_requests'] == 3 and snap['dock_resends'] == 2 and snap['dock_request_failures'] == 1
    assert any(lv == 'error' and 'giving up' in msg for lv, msg in log.lines)


def test_005_R30_dock_resend_new_episode_after_leaving_cleaning_gets_three_attempts():
    m = episode()
    m.on_dock_timeout()
    m.on_dock_timeout()
    m.on_mode('CHARGED')
    m.on_mode('CLEANING')
    m.on_cover_result(True)
    assert kinds(m.on_dock_timeout()) == DOCK


def test_005_R30_dock_resend_not_when_the_stop_lock_came_on():
    m = episode()
    m.locked = True                                        # e.g. a lock raised in between
    log = Log()
    m._log = log
    assert m.on_dock_timeout() == []
    assert 'stop lock is on' in log.text()
    assert m.on_dock_timeout() == []


def test_005_R30_dock_resend_not_when_the_mode_changed():
    m = episode()
    assert kinds(m.on_mode('IDLE')) == ['cancel_dock_timer']
    assert m.on_dock_timeout() == []


def test_005_R30_dock_resend_not_when_a_goal_started_in_between():
    m = episode()
    m.submode = COVERING                                   # a goal started in between
    log = Log()
    m._log = log
    assert m.on_dock_timeout() == []
    assert 'a goal is running' in log.text()


def test_005_R30_dock_resend_not_when_the_flag_is_off():
    m = episode()
    m.dock_after_coverage = False
    assert m.on_dock_timeout() == []


def test_005_R30_dock_when_idle_flag_off_keeps_the_001_behaviour():
    m = covering(dock_after_coverage=False)
    assert m.on_cover_result(True) == []
    m.on_stuck()
    m.on_escape_result(False)
    assert kinds(m.reset()) == ['lock_stop']


def test_005_R30_dock_when_idle_logs_why_it_docked():
    log = Log()
    m = covering(logger=log)
    m.on_cover_result(True)
    assert 'docking after cover_room succeeded' in log.text()
