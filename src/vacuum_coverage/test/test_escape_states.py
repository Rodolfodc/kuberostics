"""Escape states (spec 005-R08 to R11): each state class in isolation, plus transition chains inside one step()."""
import math

import pytest

from vacuum_coverage.core import escape_script as es
from vacuum_coverage.core.escape_script import Command, EscapeConfig, EscapeScript, Result
from vacuum_coverage.core.escape_states import (Done, FallbackAdvance, FallbackFace, FallbackSweep, Reverse, STATES,
                                                ScriptData, StepContext, Transition, Turn, plan_facing)

CFG = EscapeConfig()
FREE = 3.0


def ctx(data=None, pose=(0.0, 0.0, 0.0), front=FREE, rear=None, t=0.0, logs=None, cfg=CFG):
    log = (lambda lvl, msg: logs.append((lvl, msg))) if logs is not None else (lambda *_: None)
    return StepContext(t, pose, front, rear, cfg, data or ScriptData(), log)


def test_005_R08_registry_has_one_state_per_name():
    assert set(STATES) == {'REVERSE', 'TURN', 'FALLBACK_SWEEP', 'FALLBACK_FACE', 'FALLBACK_ADVANCE', 'DONE'}
    assert all(s.name == n for n, s in STATES.items())
    assert [n for n, s in STATES.items() if s.primary] == ['REVERSE', 'TURN']


def test_005_R08_front_ok_treats_no_reading_as_blocked():
    assert ctx(front=CFG.front_clearance_m).front_ok
    assert not ctx(front=CFG.front_clearance_m - 0.01).front_ok
    assert not ctx(front=None).front_ok


def test_005_R08_reverse_stays_and_drives_back():
    assert Reverse().evaluate(ctx()) == Command(-CFG.reverse_speed_m_s, 0.0)


def test_005_R08_reverse_done_after_reverse_m_transitions_to_turn():
    logs = []
    out = Reverse().evaluate(ctx(pose=(-CFG.reverse_m, 0.0, 0.0), logs=logs))
    assert out == Transition('TURN')
    assert 'reverse done' in logs[0][1] and 'rear blocked' not in logs[0][1]


def test_005_R08_reverse_rear_blocked_transitions_to_turn():
    logs = []
    out = Reverse().evaluate(ctx(rear=CFG.rear_clearance_m - 0.01, logs=logs))
    assert out == Transition('TURN') and 'rear blocked' in logs[0][1]


def test_005_R08_reverse_rear_none_is_skipped():
    assert isinstance(Reverse().evaluate(ctx(rear=None)), Command)


def test_005_R08_turn_keeps_turning_toward_the_decided_side():
    assert Turn().evaluate(ctx(ScriptData(direction=-1.0))) == Command(0.0, -CFG.turn_speed_rad_s)


def test_005_R10_turn_done_with_clear_front_finishes_with_success():
    d = ScriptData(yaw_acc=math.radians(90.0))
    out = Turn().evaluate(ctx(d))
    assert isinstance(out, Result) and out.success and out.phase == 'primary' and 'attempt 1' in out.reason


def test_005_R10_turn_done_with_blocked_front_starts_the_next_attempt():
    d = ScriptData(yaw_acc=math.radians(90.0))
    assert Turn().evaluate(ctx(d, front=0.1)) == Transition('REVERSE')
    assert d.attempt == 1


def test_005_R10_turn_target_grows_with_the_attempt():
    d = ScriptData(attempt=1, yaw_acc=math.radians(90.0))
    assert isinstance(Turn().evaluate(ctx(d)), Command)          # attempt 2 needs 135 degrees
    d.yaw_acc = math.radians(135.0)
    assert isinstance(Turn().evaluate(ctx(d)), Result)


def test_005_R10_turn_last_attempt_failed_hands_over_to_the_fallback():
    logs = []
    d = ScriptData(attempt=CFG.max_attempts - 1, yaw_acc=math.radians(200.0))
    assert Turn().evaluate(ctx(d, front=None, logs=logs)) == Transition('FALLBACK_SWEEP')
    assert d.attempt == CFG.max_attempts and 'attempts exhausted' in logs[-1][1]


def test_005_R11_sweep_entry_resets_the_fallback_clock_and_samples():
    d = ScriptData(samples=[(0.1, 1.0)])
    FallbackSweep().enter(ctx(d, t=7.5))
    assert d.t_fallback == 7.5 and d.samples == []


def test_005_R11_sweep_records_the_capped_front_clearance_and_turns():
    d = ScriptData(yaw_acc=0.5)
    assert FallbackSweep().evaluate(ctx(d, front=9.0)) == Command(0.0, CFG.turn_speed_rad_s)
    assert d.samples == [(0.5, CFG.range_cap_m)]


def test_005_R11_sweep_without_a_reading_records_nothing():
    d = ScriptData()
    FallbackSweep().evaluate(ctx(d, front=None))
    assert d.samples == []


def test_005_R11_sweep_complete_plans_the_facing_turn():
    d = ScriptData(yaw_acc=2.0 * math.pi, samples=[(1.0, 1.0), (2.0, 4.0), (3.0, 2.0)])
    assert FallbackSweep().evaluate(ctx(d)) == Transition('FALLBACK_FACE')
    assert d.face_angle == pytest.approx(2.0) and d.face_dir == 1.0


def test_005_R11_plan_facing_without_samples_means_no_turn():
    logs = []
    d = ScriptData(face_angle=1.0, face_dir=-1.0)
    plan_facing(d, lambda lvl, msg: logs.append((lvl, msg)))
    assert (d.face_angle, d.face_dir) == (0.0, 1.0) and logs[0][0] == 'WARN'


def test_005_R11_plan_facing_beyond_180_degrees_turns_the_other_way():
    d = ScriptData(samples=[(math.radians(270.0), 4.0)])
    plan_facing(d, lambda *_: None)
    assert d.face_angle == pytest.approx(math.radians(90.0)) and d.face_dir == -1.0


def test_005_R11_plan_facing_takes_the_middle_of_the_first_run_at_the_maximum():
    d = ScriptData(samples=[(0.1, 4.0), (0.2, 4.0), (0.3, 4.0), (0.4, 1.0), (0.5, 4.0)])
    plan_facing(d, lambda *_: None)
    assert d.face_angle == pytest.approx(0.2)


def test_005_R11_face_keeps_turning_until_the_facing_angle():
    d = ScriptData(face_angle=1.0, face_dir=-1.0)
    assert FallbackFace().evaluate(ctx(d)) == Command(0.0, -CFG.turn_speed_rad_s)


def test_005_R11_face_done_with_clear_front_advances():
    assert FallbackFace().evaluate(ctx(ScriptData(face_angle=0.0))) == Transition('FALLBACK_ADVANCE')


def test_005_R11_face_done_with_blocked_front_fails():
    out = FallbackFace().evaluate(ctx(ScriptData(face_angle=0.0), front=0.1))
    assert out == Result(False, 'front blocked after facing (range 0.1)', 'fallback')


def test_005_R11_advance_drives_forward():
    assert FallbackAdvance().evaluate(ctx()) == Command(CFG.reverse_speed_m_s, 0.0)


def test_005_R11_advance_succeeds_after_fallback_forward_m():
    out = FallbackAdvance().evaluate(ctx(pose=(CFG.fallback_forward_m, 0.0, 0.0)))
    assert isinstance(out, Result) and out.success and out.phase == 'fallback'


def test_005_R11_advance_fails_on_an_obstacle():
    out = FallbackAdvance().evaluate(ctx(front=CFG.front_stop_m - 0.01))
    assert isinstance(out, Result) and not out.success and 'obstacle' in out.reason


def test_005_R11_advance_without_a_reading_keeps_going():
    assert isinstance(FallbackAdvance().evaluate(ctx(front=None)), Command)


def test_005_R08_done_is_terminal_and_never_evaluated():
    with pytest.raises(RuntimeError):
        Done().evaluate(ctx())


def test_005_R08_base_state_has_no_behaviour():
    from vacuum_coverage.core.escape_states import State
    with pytest.raises(NotImplementedError):
        State().evaluate(ctx())


# --------------------------------------------------- chains of transitions inside one step()

def started(**kw):
    s = EscapeScript(EscapeConfig(**kw))
    s.start([2.0] * 360, (0.0, 0.0, 0.0), -math.pi, math.radians(1.0))
    return s


def test_005_R10_chain_reverse_blocked_then_turn_done_finishes_in_one_step():
    """REVERSE (rear blocked) -> TURN (already turned) -> Result, all inside one step() call."""
    logs = []
    # A 1 degree turn is within the angle tolerance, so entering TURN settles at once (entering resets the yaw).
    s = EscapeScript(EscapeConfig(turn_deg_base=1.0), logger=lambda lvl, msg: logs.append(msg))
    s.start([2.0] * 360, (0.0, 0.0, 0.0), -math.pi, math.radians(1.0))
    s.step(0.0, (0.0, 0.0, 0.0), FREE, None)                       # REVERSE: a command
    out = s.step(0.1, (0.0, 0.0, 0.0), FREE, 0.05)                 # rear blocked: REVERSE -> TURN -> Result
    assert out == Result(True, 'front clear (3.00 m) after attempt 1', 'primary')
    assert s.state == 'DONE'
    assert [m for m in logs if m.split(' ')[0].isupper()] == [
        'IDLE -> REVERSE (attempt 1)', 'REVERSE -> TURN (attempt 1)',
        'TURN -> DONE: success (primary): front clear (3.00 m) after attempt 1']


def test_005_R10_chain_turn_blocked_goes_back_to_reverse_in_the_same_step():
    s = started()
    s.step(0.0, (0.0, 0.0, 0.0), FREE, None)
    s.step(0.1, (0.0, 0.0, 0.0), FREE, 0.05)                       # rear blocked -> TURN, 0 deg: a command
    assert s.state == 'TURN'
    out = s.step(0.2, (0.0, 0.0, math.radians(95.0)), 0.1, 1.0)    # turned, front blocked -> REVERSE command
    assert out == Command(-0.15, 0.0) and s.state == 'REVERSE' and s.snapshot()['attempt'] == 1


def test_005_R11_chain_last_attempt_failure_enters_the_fallback_and_sweeps_in_one_step():
    s = started(max_attempts=1)
    s.step(0.0, (0.0, 0.0, 0.0), FREE, 0.05)
    out = s.step(0.1, (0.0, 0.0, math.radians(95.0)), 0.1, 1.0)    # TURN done, blocked -> FALLBACK_SWEEP
    assert out == Command(0.0, 1.0) and s.state == 'FALLBACK_SWEEP'


def test_005_R11_primary_budget_enters_the_fallback_before_evaluating():
    s = started()
    s.step(0.0, (0.0, 0.0, 0.0), FREE, None)
    out = s.step(CFG.primary_budget_s, (0.0, 0.0, 0.0), FREE, None)
    assert s.state == 'FALLBACK_SWEEP' and out == Command(0.0, 1.0)


def test_005_R11_fallback_budget_finishes_without_evaluating_a_state():
    s = started()
    s.begin_fallback(1.0, (0.0, 0.0, 0.0))
    out = s.step(1.0 + CFG.fallback_budget_s, (0.0, 0.0, 0.0), FREE, None)
    assert out == Result(False, 'fallback budget exhausted', 'fallback')


def test_005_R11_a_transition_loop_that_never_settles_is_a_bug_and_raises(monkeypatch):
    class Ping(Reverse):
        name = 'REVERSE'

        def evaluate(self, c):
            return Transition('TURN')

    class Pong(Turn):
        name = 'TURN'

        def evaluate(self, c):
            return Transition('REVERSE')

    monkeypatch.setitem(es.STATES, 'REVERSE', Ping())
    monkeypatch.setitem(es.STATES, 'TURN', Pong())
    s = started()
    with pytest.raises(RuntimeError, match='state transitions in one step'):
        s.step(0.0, (0.0, 0.0, 0.0), FREE, None)


def test_005_R08_snapshot_before_start_reports_idle():
    assert EscapeScript().snapshot() == {'state': 'IDLE', 'attempt': 0, 'success': None, 'reason': ''}


def test_005_R11_begin_fallback_before_start_is_an_error():
    with pytest.raises(RuntimeError):
        EscapeScript().begin_fallback(0.0, (0.0, 0.0, 0.0))


def test_005_R11_begin_fallback_after_the_result_changes_nothing():
    s = started()
    s.begin_fallback(0.0, (0.0, 0.0, 0.0))
    s.step(0.0, (0.0, 0.0, 0.0), 0.1, None)
    s.step(CFG.fallback_budget_s, (0.0, 0.0, 0.0), 0.1, None)      # fallback budget: DONE
    s.begin_fallback(20.0, (0.0, 0.0, 0.0))
    assert s.state == 'DONE'


def test_005_R11_c_a_negative_turn_step_is_rejected():
    assert any('turn_deg_step' in p for p in EscapeConfig(turn_deg_step=-1.0).validate())
