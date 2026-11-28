"""Unit tests of ManagerSequencer (spec 005, D-26): pure Python, simulated clock, fake managers.

Every test name cites the requirement it verifies (Art. VIII).
"""
import pytest

from vacuum_bringup.manager_sequencer import (
    Action, GuardWatch, ManagerSequencer, ManagerSpec, Outcome, Role, Severity, State, deactivation_result,
    default_specs)

CORE, NAV, OPT = 'lifecycle_manager_core', 'lifecycle_manager_nav', 'lifecycle_manager_optional'


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class FakeManagers:
    """Scripted managers. `script[(manager, action)]` is an Outcome or (Outcome, seconds taken)."""

    def __init__(self, clock, script=None):
        self.clock = clock
        self.script = script or {}
        self.calls = []                  # (manager, action, timeout_s) in order
        self.waits = []                  # (manager, timeout_s)
        self.active_script = {}          # manager -> Outcome or (Outcome, seconds)
        self.after_wait = None           # optional hook(manager)
        self.hang_on_shutdown = False    # every stop uses the whole timeout it is given

    def _outcome(self, value):
        outcome, seconds = value if isinstance(value, tuple) else (value, 0.0)
        self.clock.now += seconds
        return outcome

    def call(self, manager, action, timeout_s):
        self.calls.append((manager, action, timeout_s))
        if self.hang_on_shutdown and action is Action.SHUTDOWN:
            self.clock.now += timeout_s
            return Outcome.TIMEOUT
        return self._outcome(self.script.get((manager, action), Outcome.OK))

    def wait_active(self, manager, timeout_s):
        self.waits.append((manager, timeout_s))
        outcome = self._outcome(self.active_script.get(manager, Outcome.OK))
        if self.after_wait:
            self.after_wait(manager)
        return outcome


class Recorder:
    def __init__(self):
        self.notes = []
        self.logs = []

    def notify(self, severity, code, text):
        self.notes.append((severity, code))

    def log(self, level, message):
        self.logs.append((level, message))


def build(script=None, specs=None, startup_timeout_s=30.0, shutdown_timeout_s=15.0):
    clock = FakeClock()
    managers = FakeManagers(clock, script)
    rec = Recorder()
    seq = ManagerSequencer(specs or default_specs([CORE, NAV, OPT]), managers.call, managers.wait_active,
                           clock, rec.log, rec.notify, startup_timeout_s=startup_timeout_s,
                           shutdown_timeout_s=shutdown_timeout_s)
    return seq, managers, rec, clock


def startups(managers):
    return [m for m, a, _ in managers.calls if a is Action.STARTUP]


def pairs(managers):
    return [(m, a) for m, a, _ in managers.calls]


def test_005_R35_starts_core_then_nav_then_optional_each_after_the_previous_is_active():
    events = []
    clock = FakeClock()

    def call(manager, action, timeout_s):
        events.append(('call', manager))
        return Outcome.OK

    def wait(manager, timeout_s):
        events.append(('wait', manager))
        return Outcome.OK

    seq = ManagerSequencer(default_specs([CORE, NAV, OPT]), call, wait, clock)
    assert seq.state is State.NOT_STARTED
    assert seq.run_startup() is State.ALL_ACTIVE
    # the next manager is not called before the previous one reported is_active
    assert events == [('call', CORE), ('wait', CORE), ('call', NAV), ('wait', NAV), ('call', OPT), ('wait', OPT)]


def test_005_R35_manager_that_never_becomes_active_is_declared_failed_after_the_timeout():
    seq, managers, rec, clock = build()
    managers.active_script[NAV] = (Outcome.TIMEOUT, 30.0)
    seq.run_startup()
    result = next(r for r in seq.results if r.manager == NAV and r.action is Action.STARTUP)
    assert result.outcome is Outcome.TIMEOUT
    assert dict(managers.waits)[NAV] <= 30.0
    assert clock.now == pytest.approx(30.0)
    assert seq.state is State.DEGRADED_NAV


def test_005_R35_wait_budget_is_what_is_left_of_the_startup_timeout_after_the_call():
    seq, managers, _, _ = build({(CORE, Action.STARTUP): (Outcome.OK, 12.0)}, startup_timeout_s=30.0)
    seq.run_startup()
    assert dict(managers.waits)[CORE] == pytest.approx(18.0)
    assert managers.calls[0][2] == pytest.approx(30.0)


def test_005_R35_a_call_that_takes_the_whole_timeout_gets_only_the_grace_poll_and_fails_the_step():
    seq, managers, _, _ = build({(NAV, Action.STARTUP): (Outcome.TIMEOUT, 30.0)})
    managers.active_script[NAV] = Outcome.TIMEOUT
    seq.run_startup()
    assert dict(managers.waits)[NAV] == pytest.approx(5.0)          # reply_grace_s, not the (used up) timeout
    assert next(r for r in seq.results if r.manager == NAV).outcome is Outcome.TIMEOUT


def test_005_R36_core_failure_does_not_start_nav_or_optional():
    seq, managers, rec, _ = build({(CORE, Action.STARTUP): Outcome.FAILED})
    assert seq.run_startup() is State.FAILED_CORE
    assert startups(managers) == [CORE]
    assert (Severity.ERROR, 'CORE_START_FAILED') in rec.notes
    assert [r.manager for r in seq.results if r.outcome is Outcome.SKIPPED] == [NAV, OPT]


def test_005_R36_core_that_never_becomes_active_is_also_failed_core():
    seq, managers, rec, _ = build()
    managers.active_script[CORE] = Outcome.TIMEOUT
    assert seq.run_startup() is State.FAILED_CORE
    assert startups(managers) == [CORE]


def test_005_R36_nav_failure_keeps_core_leaves_nav_inactive_and_still_tries_optional():
    seq, managers, rec, _ = build({(NAV, Action.STARTUP): Outcome.FAILED})
    assert seq.run_startup() is State.DEGRADED_NAV
    assert startups(managers) == [CORE, NAV, OPT]
    assert (Severity.WARN, 'NAV_UNAVAILABLE') in rec.notes
    # a partially started nav manager is reset, so no nav node is left active
    assert (NAV, Action.RESET) in pairs(managers)
    # ... and whatever the manager left active is deactivated node by node (Jazzy aborts the reset early)
    assert (NAV, Action.DEACTIVATE_NODES) in pairs(managers)
    assert pairs(managers).index((NAV, Action.RESET)) < pairs(managers).index((NAV, Action.DEACTIVATE_NODES))
    assert (CORE, Action.RESET) not in pairs(managers)
    assert (CORE, Action.DEACTIVATE_NODES) not in pairs(managers)


def test_005_R36_optional_failure_does_not_stop_core_or_nav():
    seq, managers, rec, _ = build({(OPT, Action.STARTUP): Outcome.FAILED})
    assert seq.run_startup() is State.DEGRADED_OPTIONAL
    assert startups(managers) == [CORE, NAV, OPT]
    assert [n for n in rec.notes if n[0] is Severity.ERROR] == []
    assert [(m, a) for m, a, _t in managers.calls
            if m != OPT and a in (Action.RESET, Action.SHUTDOWN, Action.PAUSE, Action.DEACTIVATE_NODES)] == []


def test_005_R36_nav_and_optional_both_failing_reports_the_worse_state():
    seq, _, rec, _ = build({(NAV, Action.STARTUP): Outcome.FAILED, (OPT, Action.STARTUP): Outcome.FAILED})
    assert seq.run_startup() is State.DEGRADED_NAV
    assert {c for _, c in rec.notes} >= {'NAV_UNAVAILABLE', 'OPTIONAL_UNAVAILABLE'}


def test_005_R36_stop_guard_lost_while_running_deactivates_nav_and_raises_error():
    seq, managers, rec, _ = build()
    seq.run_startup()
    seq.on_stop_guard_lost()
    assert (NAV, Action.PAUSE) in pairs(managers)
    assert (NAV, Action.DEACTIVATE_NODES) in pairs(managers)
    assert (Severity.ERROR, 'STOP_GUARD_LOST') in rec.notes
    assert seq.state is State.DEGRADED_NAV


def test_005_R36_stop_guard_lost_is_reported_once():
    seq, managers, rec, _ = build()
    seq.run_startup()
    seq.on_stop_guard_lost()
    seq.on_stop_guard_lost()
    assert rec.notes.count((Severity.ERROR, 'STOP_GUARD_LOST')) == 1
    assert [a for _, a, _ in managers.calls].count(Action.PAUSE) == 1
    assert [a for _, a, _ in managers.calls].count(Action.DEACTIVATE_NODES) == 1


def test_005_R36_stop_guard_lost_in_failed_core_does_nothing():
    seq, managers, rec, _ = build({(CORE, Action.STARTUP): Outcome.FAILED})
    seq.run_startup()
    before = len(managers.calls)
    seq.on_stop_guard_lost()
    assert len(managers.calls) == before
    assert (Severity.ERROR, 'STOP_GUARD_LOST') not in rec.notes


def test_005_R36_stop_guard_lost_during_startup_is_handled_when_startup_ends():
    seq, managers, rec, _ = build()
    managers.after_wait = lambda m: seq.on_stop_guard_lost() if m == NAV else None    # lost while starting nav
    seq.run_startup()
    assert (Severity.ERROR, 'STOP_GUARD_LOST') in rec.notes
    assert (NAV, Action.PAUSE) in pairs(managers)
    assert (NAV, Action.DEACTIVATE_NODES) in pairs(managers)
    assert pairs(managers).index((OPT, Action.STARTUP)) < pairs(managers).index((NAV, Action.PAUSE))
    assert seq.state is State.DEGRADED_NAV


def test_005_R36_stop_guard_lost_before_startup_is_not_forgotten():
    seq, managers, rec, _ = build()
    seq.on_stop_guard_lost()
    seq.run_startup()
    assert (Severity.ERROR, 'STOP_GUARD_LOST') in rec.notes
    assert (NAV, Action.PAUSE) in pairs(managers)


def test_005_R37_shutdown_goes_in_reverse_order_core_last():
    seq, managers, _, _ = build()
    seq.run_startup()
    managers.calls.clear()
    seq.run_shutdown()
    assert pairs(managers) == [(OPT, Action.SHUTDOWN), (NAV, Action.SHUTDOWN), (CORE, Action.SHUTDOWN)]
    assert seq.state is State.SHUTTING_DOWN


def test_005_R37_a_failing_stop_does_not_prevent_the_next_one():
    seq, managers, _, _ = build({(NAV, Action.SHUTDOWN): Outcome.FAILED, (OPT, Action.SHUTDOWN): Outcome.FAILED})
    seq.run_startup()
    managers.calls.clear()
    results = seq.run_shutdown()
    assert [m for m, _ in pairs(managers)] == [OPT, NAV, CORE]
    assert [r.outcome for r in results] == [Outcome.FAILED, Outcome.FAILED, Outcome.OK]


def test_005_R37_shutdown_ends_within_manager_shutdown_timeout_and_still_tries_every_manager():
    seq, managers, _, clock = build({}, shutdown_timeout_s=15.0)
    seq.run_startup()
    managers.hang_on_shutdown = True
    t0 = clock.now
    results = seq.run_shutdown()
    assert clock.now - t0 <= 15.0 + 1e-9
    assert [r.manager for r in results] == [OPT, NAV, CORE]      # stop_guard's manager is not skipped
    assert all(r.outcome is Outcome.TIMEOUT for r in results)


def test_005_R37_unused_shutdown_time_rolls_over_to_the_next_manager():
    seq, managers, _, _ = build(shutdown_timeout_s=15.0)
    seq.run_startup()
    managers.calls.clear()
    seq.run_shutdown()
    assert [t for _, _, t in managers.calls] == pytest.approx([5.0, 7.5, 15.0])


def test_005_R37_shutdown_after_core_failure_stops_only_what_was_started():
    seq, managers, _, _ = build({(CORE, Action.STARTUP): Outcome.FAILED})
    seq.run_startup()
    managers.calls.clear()
    seq.run_shutdown()
    assert pairs(managers) == [(CORE, Action.SHUTDOWN)]


def test_005_R37_double_shutdown_is_a_no_op_that_returns_the_same_results():
    seq, managers, rec, _ = build()
    seq.run_startup()
    first = seq.run_shutdown()
    n = len(managers.calls)
    assert seq.run_shutdown() == first
    assert len(managers.calls) == n


def test_005_R37_shutdown_before_startup_calls_nothing():
    seq, managers, _, _ = build()
    assert seq.run_shutdown() == []
    assert managers.calls == []


def test_005_R37_abort_during_startup_skips_the_rest_and_shutdown_stops_only_started_managers():
    seq, managers, _, _ = build()
    managers.after_wait = lambda m: seq.request_abort() if m == CORE else None
    seq.run_startup()
    assert startups(managers) == [CORE]
    managers.calls.clear()
    seq.run_shutdown()
    assert pairs(managers) == [(CORE, Action.SHUTDOWN)]


def test_005_R35_every_transition_is_logged():
    seq, _, rec, _ = build({(NAV, Action.STARTUP): Outcome.FAILED})
    seq.run_startup()
    seq.run_shutdown()
    text = '\n'.join(m for _, m in rec.logs)
    for state in ('STARTING_CORE', 'STARTING_NAV', 'STARTING_OPTIONAL', 'DEGRADED_NAV', 'SHUTTING_DOWN'):
        assert state in text


def test_005_R35_metrics_report_state_and_per_step_durations():
    seq, _, _, _ = build({(CORE, Action.STARTUP): (Outcome.OK, 2.0)})
    seq.run_startup()
    m = seq.metrics()
    assert m['state'] == 'ALL_ACTIVE'
    assert m['startup_lifecycle_manager_core_s'] == pytest.approx(2.0)
    assert m['notifications'] == 0


def test_005_R36_metrics_carry_the_notification_codes_so_periodic_telemetry_shows_them():
    seq, _, _, _ = build({(NAV, Action.STARTUP): Outcome.FAILED})
    seq.run_startup()
    assert seq.metrics()['codes'] == 'NAV_UNAVAILABLE'


def test_005_R35_the_manager_list_comes_from_configuration():
    seq, managers, _, _ = build(specs=default_specs([CORE, OPT]))
    assert seq.run_startup() is State.ALL_ACTIVE
    assert startups(managers) == [CORE, OPT]


def test_005_R35_specs_reject_unknown_names_and_a_first_manager_that_is_not_core():
    with pytest.raises(ValueError):
        default_specs([CORE, 'lifecycle_manager_other'])
    with pytest.raises(ValueError):
        default_specs([NAV, CORE])
    with pytest.raises(ValueError):
        default_specs([])
    assert default_specs([CORE, NAV, OPT]) == [
        ManagerSpec(CORE, Role.CORE), ManagerSpec(NAV, Role.NAV), ManagerSpec(OPT, Role.OPTIONAL)]


def test_005_R36_guard_watch_a_stop_guard_that_is_not_active_is_lost_at_once():
    assert GuardWatch().feed('not_active') is True


def test_005_R36_guard_watch_one_unreachable_sample_is_not_a_loss_two_in_a_row_are():
    watch = GuardWatch()
    assert watch.feed('unreachable') is False
    assert watch.feed('active') is False          # an answer resets the count
    assert watch.feed('unreachable') is False
    assert watch.feed('unreachable') is True


def test_005_R36_guard_watch_active_then_not_active_is_a_loss():
    watch = GuardWatch()
    assert watch.feed('active', 0.0) is False
    assert watch.feed('not_active', 1.0) is True


def test_005_R36_guard_watch_unreachable_twice_then_active_is_a_recovery_not_a_loss():
    watch = GuardWatch(unreachable_limit=3)
    assert [watch.feed('unreachable', t) for t in (0.0, 1.0)] == [False, False]
    assert watch.feed('active', 2.0) is False
    assert watch.unreachable_count == 0
    assert watch.feed('unreachable', 3.0) is False        # the count restarted


def test_005_R36_guard_watch_a_burst_of_close_samples_counts_as_one_hiccup():
    watch = GuardWatch(unreachable_limit=2, min_spacing_s=0.9)
    assert watch.feed('unreachable', 10.00) is False
    assert watch.feed('unreachable', 10.05) is False       # event-triggered, too close: not counted
    assert watch.feed('unreachable', 10.10) is False
    assert watch.unreachable_count == 1
    assert watch.feed('unreachable', 11.00) is True        # a second sample a poll period later is a loss


def test_005_R36_stop_guard_lost_reported_before_startup_is_applied_after_it():
    # the safe-guard branch (pending flag), also covered by the startup tests above; here with the guard
    # reported before the first manager is touched
    seq, managers, rec, _ = build()
    seq.on_stop_guard_lost()
    assert managers.calls == []
    seq.run_startup()
    assert (NAV, Action.PAUSE) in pairs(managers)


def build_with_empty(empty):
    clock = FakeClock()
    managers = FakeManagers(clock)
    rec = Recorder()
    seq = ManagerSequencer(default_specs([CORE, NAV, OPT]), managers.call, managers.wait_active, clock,
                           rec.log, rec.notify, has_nodes=lambda manager: manager not in empty)
    return seq, managers, rec


def test_005_R35_a_manager_without_nodes_is_skipped_and_is_not_a_failure():
    seq, managers, rec = build_with_empty({NAV, OPT})
    assert seq.run_startup() is State.ALL_ACTIVE
    assert startups(managers) == [CORE]
    assert dict(managers.waits).keys() == {CORE}
    skipped = [r for r in seq.results if r.outcome is Outcome.SKIPPED]
    assert [r.manager for r in skipped] == [NAV, OPT] and all('no nodes' in r.detail for r in skipped)
    assert not any(code.endswith('UNAVAILABLE') for _, code in rec.notes)
    assert any(f'{NAV}: no nodes configured, skipped' in message for _, message in rec.logs)


def test_005_R35_an_empty_manager_in_the_middle_does_not_block_the_next_one():
    seq, managers, _ = build_with_empty({NAV})
    assert seq.run_startup() is State.ALL_ACTIVE
    assert startups(managers) == [CORE, OPT]


def test_005_R37_a_skipped_manager_is_not_shut_down():
    seq, managers, _ = build_with_empty({OPT})
    seq.run_startup()
    seq.run_shutdown()
    assert (OPT, Action.SHUTDOWN) not in pairs(managers)


def test_005_R36_the_core_manager_is_never_skipped():
    seq, managers, _ = build_with_empty({CORE})
    seq.run_startup()
    assert startups(managers)[0] == CORE


def test_005_R35_without_has_nodes_every_manager_is_started_as_before():
    seq, managers, _, _ = build()
    assert seq.run_startup() is State.ALL_ACTIVE
    assert startups(managers) == [CORE, NAV, OPT]


def test_005_R35_telemetry_tells_skipped_from_active_and_failed():
    seq, managers, _ = build_with_empty({NAV})
    managers.active_script[OPT] = Outcome.TIMEOUT
    seq.run_startup()
    metrics = seq.metrics()
    assert metrics[f'startup_{CORE}_outcome'] == 'OK'
    assert metrics[f'startup_{NAV}_outcome'] == 'SKIPPED'
    assert metrics[f'startup_{OPT}_outcome'] == 'TIMEOUT'
    assert seq.state is State.DEGRADED_OPTIONAL      # the skipped one did not degrade anything


# ---- a lost reply (rclpy "failed to send response (timeout)" under load) must not be taken for a failure

def test_005_R36_lost_startup_reply_but_manager_became_active_is_success():
    seq, managers, rec, clock = build({(NAV, Action.STARTUP): (Outcome.TIMEOUT, 30.0)})
    assert seq.run_startup() is State.ALL_ACTIVE
    result = next(r for r in seq.results if r.manager == NAV and r.action is Action.STARTUP)
    assert result.outcome is Outcome.OK
    assert any('reply' in message and NAV in message for _, message in rec.logs)
    assert not any(code.endswith('UNAVAILABLE') for _, code in rec.notes)


def test_005_R36_lost_startup_reply_and_manager_never_active_is_still_a_timeout():
    seq, managers, rec, clock = build({(NAV, Action.STARTUP): (Outcome.TIMEOUT, 30.0)})
    managers.active_script[NAV] = (Outcome.TIMEOUT, 5.0)
    assert seq.run_startup() is State.DEGRADED_NAV
    result = next(r for r in seq.results if r.manager == NAV and r.action is Action.STARTUP)
    assert result.outcome is Outcome.TIMEOUT
    assert clock.now <= 2 * (30.0 + 5.0) + 1e-9                # one resend, each with the grace poll
    assert dict(managers.waits)[NAV] == 5.0


def test_005_R36_lost_core_startup_reply_is_recovered_too():
    seq, managers, _, _ = build({(CORE, Action.STARTUP): (Outcome.TIMEOUT, 30.0)})
    assert seq.run_startup() is State.ALL_ACTIVE


def test_005_R36_a_failed_startup_reply_is_not_second_guessed():
    seq, managers, _, _ = build({(NAV, Action.STARTUP): Outcome.FAILED})
    assert seq.run_startup() is State.DEGRADED_NAV
    assert managers.waits.count((NAV, 30.0)) == 0 and NAV not in dict(managers.waits)


def test_005_R36_no_grace_poll_when_an_abort_arrives_during_the_lost_reply():
    clock = FakeClock()
    managers = FakeManagers(clock, {(NAV, Action.STARTUP): (Outcome.TIMEOUT, 30.0)})
    holder = []

    def call(manager, action, timeout_s):
        outcome = managers.call(manager, action, timeout_s)
        if manager == NAV and action is Action.STARTUP:
            holder[0].request_abort()               # shutdown requested while the reply was awaited
        return outcome

    holder.append(ManagerSequencer(default_specs([CORE, NAV]), call, managers.wait_active, clock))
    holder[0].run_startup()
    assert NAV not in dict(managers.waits)


def test_005_R36_startup_timeout_is_per_reply_worst_case_is_twice_budget_plus_grace():
    seq, managers, _, clock = build({(CORE, Action.STARTUP): (Outcome.TIMEOUT, 30.0)})
    managers.active_script[CORE] = (Outcome.TIMEOUT, 5.0)
    seq.run_startup()
    assert clock.now == pytest.approx(70.0)               # 2 * (startup_timeout_s + reply_grace_s)


@pytest.mark.parametrize('outcome,success,active_after,expected', [
    (Outcome.OK, True, None, Outcome.OK),
    (Outcome.OK, False, None, Outcome.FAILED),
    (Outcome.TIMEOUT, False, False, Outcome.OK),        # reply lost, node is no longer active
    (Outcome.TIMEOUT, False, True, Outcome.FAILED),     # reply lost and the node is still active
    (Outcome.TIMEOUT, False, None, Outcome.FAILED),     # reply lost and get_state unknown
    (Outcome.FAILED, False, False, Outcome.FAILED),
])
def test_005_R37_deactivation_result_confirms_a_lost_reply_with_the_node_state(outcome, success, active_after, expected):
    assert deactivation_result(outcome, success, active_after) is expected


def build_dropping_first_request(drop_requests=1):
    """Managers whose first `drop_requests` startup commands never reach the manager (request lost: no reply and the
    manager does not start); is_active is false until a command got through."""
    clock = FakeClock()
    state = {'sent': 0, 'started': False}
    calls = []
    rec = Recorder()

    def call(manager, action, timeout_s):
        calls.append((manager, action))
        if action is Action.STARTUP and manager == NAV:
            state['sent'] += 1
            if state['sent'] <= drop_requests:
                clock.now += timeout_s
                return Outcome.TIMEOUT
            state['started'] = True
        return Outcome.OK

    def wait_active(manager, timeout_s):
        if manager == NAV and not state['started']:
            clock.now += timeout_s
            return Outcome.TIMEOUT
        return Outcome.OK

    seq = ManagerSequencer(default_specs([CORE, NAV]), call, wait_active, clock, rec.log, rec.notify)
    return seq, calls, rec, clock


def test_005_R36_a_lost_request_is_resent_once_and_the_manager_starts():
    seq, calls, rec, _ = build_dropping_first_request(drop_requests=1)
    assert seq.run_startup() is State.ALL_ACTIVE
    assert calls.count((NAV, Action.STARTUP)) == 2
    assert any('reply lost and manager not active, resending startup' in m and NAV in m for _, m in rec.logs)
    result = next(r for r in seq.results if r.manager == NAV)
    assert result.outcome is Outcome.OK and 'resent' in result.detail


def test_005_R36_two_lost_requests_still_end_in_timeout_within_the_bound():
    seq, calls, _, clock = build_dropping_first_request(drop_requests=2)
    assert seq.run_startup() is State.DEGRADED_NAV
    assert calls.count((NAV, Action.STARTUP)) == 2              # resent once, not forever
    result = next(r for r in seq.results if r.manager == NAV)
    assert result.outcome is Outcome.TIMEOUT and 'resent' in result.detail
    assert clock.now <= 2 * (30.0 + 5.0) + 1e-9


def test_005_R36_a_reply_that_arrived_but_manager_never_active_is_not_resent():
    seq, managers, _, _ = build()
    managers.active_script[NAV] = (Outcome.TIMEOUT, 30.0)
    seq.run_startup()
    assert startups(managers).count(NAV) == 1


def test_005_R36_no_resend_after_an_abort():
    clock = FakeClock()
    managers = FakeManagers(clock, {(NAV, Action.STARTUP): (Outcome.TIMEOUT, 30.0)})
    holder = []

    def call(manager, action, timeout_s):
        outcome = managers.call(manager, action, timeout_s)
        if manager == NAV:
            holder[0].request_abort()
        return outcome

    holder.append(ManagerSequencer(default_specs([CORE, NAV]), call, managers.wait_active, clock))
    holder[0].run_startup()
    assert startups(managers).count(NAV) == 1


def build_slow_first_request(serve_s, resend_reply=Outcome.FAILED, in_progress=True):
    """The first startup command is served slowly: no reply within the timeout, the nodes are transitioning, and the
    manager becomes active `serve_s` seconds after the command was sent. A second command is answered `resend_reply`
    (success=false: the nodes are already active), as the real manager does."""
    clock = FakeClock()
    state = {'sent': 0, 'active_at': None}
    calls = []

    def is_active():
        return state['active_at'] is not None and clock.now >= state['active_at']

    def call(manager, action, timeout_s):
        calls.append((manager, action))
        if action is Action.STARTUP and manager == NAV:
            state['sent'] += 1
            if state['sent'] == 1:
                state['active_at'] = clock.now + serve_s
                clock.now += timeout_s
                return Outcome.TIMEOUT
            return resend_reply
        return Outcome.OK

    def wait_active(manager, timeout_s):
        if manager != NAV:
            return Outcome.OK
        end = clock.now + timeout_s
        if is_active() or (state['active_at'] is not None and state['active_at'] <= end):
            clock.now = max(clock.now, state['active_at'])
            return Outcome.OK
        clock.now = end
        return Outcome.TIMEOUT

    seq = ManagerSequencer(default_specs([CORE, NAV]), call, wait_active, clock,
                           transition_in_progress=lambda m: in_progress and m == NAV)
    return seq, calls, clock


def test_005_R36_a_slow_but_served_first_startup_is_not_resent_and_succeeds():
    seq, calls, clock = build_slow_first_request(serve_s=50.0)          # active 50 s after sending
    assert seq.run_startup() is State.ALL_ACTIVE
    assert calls.count((NAV, Action.STARTUP)) == 1
    result = next(r for r in seq.results if r.manager == NAV)
    assert result.outcome is Outcome.OK and 'transition in progress' in result.detail


def test_005_R36_a_startup_that_stays_in_progress_forever_ends_in_timeout_within_the_bound():
    seq, calls, clock = build_slow_first_request(serve_s=1e9)
    assert seq.run_startup() is State.DEGRADED_NAV
    assert calls.count((NAV, Action.STARTUP)) == 1
    assert clock.now <= 2 * (30.0 + 5.0) + 1e-9


def test_005_R36_no_transition_in_progress_still_resends_a_lost_request():
    seq, calls, _ = build_slow_first_request(serve_s=1e9, resend_reply=Outcome.OK, in_progress=False)
    seq.run_startup()
    assert calls.count((NAV, Action.STARTUP)) == 2


def test_005_R36_a_refused_resend_is_not_a_failure_when_the_manager_is_active():
    # nodes looked idle at the check, then the first command got through: the resend gets success=false
    seq, calls, clock = build_slow_first_request(serve_s=36.0, in_progress=False)
    assert seq.run_startup() is State.ALL_ACTIVE
    assert calls.count((NAV, Action.STARTUP)) == 2
    assert next(r for r in seq.results if r.manager == NAV).outcome is Outcome.OK


def test_005_R36_a_refused_resend_with_a_manager_that_is_not_active_is_a_failure():
    seq, calls, clock = build_slow_first_request(serve_s=1e9, in_progress=False)
    assert seq.run_startup() is State.DEGRADED_NAV
    assert next(r for r in seq.results if r.manager == NAV).outcome is Outcome.FAILED
    assert clock.now <= 2 * (30.0 + 5.0) + 1e-9
