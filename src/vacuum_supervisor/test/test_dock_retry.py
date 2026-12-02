"""The dock request is retried indefinitely (owner decision, extends 005-R30): ERROR DOCK_REQUEST_FAILED after every
3 unanswered requests, INFO DOCK_REQUEST_OK when the mode becomes AUTODOCKING, the retry ends (INFO, not an error)
when the conditions of the first request stop holding. Pure logic, no ROS."""
from vacuum_supervisor.submode_machine import COVERING, NONE, SubmodeMachine


class Log:
    def __init__(self):
        self.lines = []

    def __getattr__(self, level):
        return lambda msg: self.lines.append((level, msg))

    def text(self, level=None):
        return ' | '.join(m for lv, m in self.lines if level in (None, lv))


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def kinds(fx):
    return [e.kind for e in fx]


def episode(**kw):
    clock = kw.setdefault('clock', Clock())
    log = kw.setdefault('logger', Log())
    m = SubmodeMachine(**kw)
    m.on_mode('CLEANING')
    m.on_cover_result(True)
    return m, clock, log


def fails(fx):
    return [e for e in fx if e.kind == 'notify' and e.value[1] == 'DOCK_REQUEST_FAILED']


def timers(fx):
    return [e.value for e in fx if e.kind == 'start_dock_timer']


def test_005_R30_three_unanswered_requests_publish_one_failure_and_keep_retrying():
    m, _, _ = episode()
    assert fails(m.on_dock_timeout()) == []               # attempt 2 sent
    assert fails(m.on_dock_timeout()) == []               # attempt 3 sent
    fx = m.on_dock_timeout()                               # attempt 3 unanswered: report, send attempt 4
    assert len(fails(fx)) == 1 and 'request_dock' in kinds(fx)
    text = fails(fx)[0].value[2]
    assert 'docking not reached after 3 requests (dock_request_timeout_s each), still retrying' in text
    assert '3 requests so far' in text
    assert m.snapshot()['dock_request_failures'] == 1


def test_005_R30_the_failure_is_published_again_after_every_three_more_requests():
    m, _, _ = episode()
    published = []
    for attempt in range(2, 11):                           # unanswered timeouts that send attempts 2 .. 10
        fx = m.on_dock_timeout()
        if fails(fx):
            published.append(attempt - 1)                  # the report is for the attempts sent so far
    assert published == [3, 6, 9]
    snap = m.snapshot()
    assert snap['dock_request_failures'] == 3 and snap['dock_requests'] == 10 and snap['dock_resends'] == 9


def test_005_R30_timer_periods_first_three_waits_then_the_retry_period():
    m, _, _ = episode()
    waits = [timers(m.on_dock_timeout())[0] for _ in range(6)]       # waits after attempts 2 .. 7
    assert waits == ['first', 'first', 'retry', 'retry', 'retry', 'retry']


def test_005_R30_the_first_request_waits_the_request_timeout():
    m = SubmodeMachine()
    m.on_mode('CLEANING')
    assert timers(m.on_cover_result(True)) == ['first']


def test_005_R30_each_request_is_logged_with_attempt_episode_why_and_elapsed():
    m, clock, log = episode()
    clock.t += 30.0
    m.on_dock_timeout()
    clock.t += 30.0
    m.on_dock_timeout()
    text = log.text()
    assert 'dock request attempt 1 (episode 1, docking after cover_room succeeded' in text
    assert 'dock request attempt 2 (episode 1, resend, elapsed 30.0 s)' in text
    assert 'dock request attempt 3 (episode 1, resend, elapsed 60.0 s)' in text


def test_005_R30_success_after_n_attempts_notifies_ok_counts_and_resets():
    m, clock, log = episode()
    for _ in range(4):
        m.on_dock_timeout()                                # attempts 2 .. 5
    clock.t += 95.0
    fx = m.on_mode('AUTODOCKING')
    ok = [e for e in fx if e.kind == 'notify']
    assert len(ok) == 1 and ok[0].value[:2] == ('INFO', 'DOCK_REQUEST_OK')
    assert 'attempt 5' in ok[0].value[2] and '95.0 s' in ok[0].value[2]
    assert 'cancel_dock_timer' in kinds(fx)                # no timer leak
    assert m.snapshot()['dock_request_successes'] == 1
    assert m._dock_attempts == 0
    assert 'dock request ok' in log.text('info')
    assert m.on_dock_timeout() == []                       # a late timer does nothing


def test_005_R30_ok_also_cancels_a_coverage_goal_like_before():
    m = SubmodeMachine(battery_dock_threshold=0.5)
    m.on_mode('CLEANING')
    m.on_battery(0.3)                                      # battery episode: cancel_actions already sent
    fx = m.on_mode('AUTODOCKING')
    assert 'notify' in kinds(fx) and m.submode == NONE


def test_005_R30_autodocking_without_a_request_publishes_no_ok():
    m = SubmodeMachine()
    m.on_mode('CLEANING')                                  # covering, nothing requested
    fx = m.on_mode('AUTODOCKING')
    assert [e for e in fx if e.kind == 'notify'] == []
    assert m.snapshot()['dock_request_successes'] == 0


def test_005_R30_retry_cancelled_by_the_stop_lock_is_info_and_leaks_no_timer():
    m, _, log = episode()
    m.on_dock_timeout()
    m.locked = True
    assert m.on_dock_timeout() == []
    assert 'dock retry cancelled: stop lock is on' in log.text('info')
    assert log.text('error') == ''
    assert m._dock_timer_active is False
    assert m.on_dock_timeout() == []


def test_005_R30_the_stop_lock_raised_by_a_failed_escape_cancels_the_timer_at_once():
    m = SubmodeMachine()
    log = Log()
    m._log = log
    m.on_mode('CLEANING')
    m.on_cover_result(True)
    fx = m._fail('test')
    assert 'cancel_dock_timer' in kinds(fx)
    assert m._dock_timer_active is False
    assert 'dock retry cancelled: stop lock is on' in log.text('info')


def test_005_R30_retry_cancelled_by_a_mode_change_is_info():
    m, _, log = episode()
    m.on_dock_timeout()
    fx = m.on_mode('IDLE')
    assert kinds(fx) == ['cancel_dock_timer']
    assert 'dock retry cancelled: mode IDLE' in log.text('info')
    assert m.on_dock_timeout() == []


def test_005_R30_retry_cancelled_when_a_goal_started():
    m, _, log = episode()
    m.submode = COVERING
    assert m.on_dock_timeout() == []
    assert 'dock retry cancelled: a goal is running' in log.text('info')
    assert m._dock_timer_active is False


def test_005_R30_retry_cancelled_when_dock_after_coverage_is_off_but_not_for_the_battery_rule():
    m, _, log = episode()
    m.dock_after_coverage = False
    assert m.on_dock_timeout() == []
    assert 'dock_after_coverage is off' in log.text('info')
    b = SubmodeMachine(dock_after_coverage=False, battery_dock_threshold=0.5)
    b.on_mode('CLEANING')
    b.on_battery(0.2)
    assert 'request_dock' in kinds(b.on_dock_timeout())     # the battery condition still holds


def test_005_R30_a_new_episode_gets_a_new_id_and_a_fresh_attempt_count():
    m, _, log = episode()
    m.on_dock_timeout()
    m.on_mode('CHARGED')
    m.on_mode('CLEANING')
    m.on_cover_result(True)
    assert 'dock request attempt 1 (episode 2' in log.text()
    assert m._dock_attempts == 1
