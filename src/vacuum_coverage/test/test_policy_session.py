"""Tests of the policy phase of the escape (spec 008-R14, R15, R16, R17): `PolicyEscapeSession`, `PolicyHolder`,
`EscapeScript.begin_fallback`. No ROS. Each test cites the requirement it verifies."""
import math
import os
import threading

import pytest
from policy_weights import overflow_document, stub_document, write_weights

from vacuum_coverage.core import policy_loader
from vacuum_coverage.core.escape_policy import PolicyError, PolicyInference
from vacuum_coverage.core.escape_script import Command, EscapeConfig, EscapeScript
from vacuum_coverage.core.escape_session import EscapeSession, Final
from vacuum_coverage.core.policy_loader import PolicyHolder
from vacuum_coverage.core.policy_session import PolicyEscapeSession
from vacuum_coverage.core.policy_stats import PolicyStats

CFG = EscapeConfig(primary_budget_s=1.0, fallback_budget_s=11.5, default_timeout_s=17.0)
EVENT = [1.0] * 180 + [2.0] * 180          # left side larger: turn left
RANGES = [0.3] * 360


def logs():
    out = []
    return out, lambda level, msg: out.append((level, msg))


def session(policy, cfg=CFG, logger=None):
    s = PolicyEscapeSession(cfg, policy, logger=logger or (lambda *_: None))
    s.start(0.0, EVENT, (0.0, 0.0, 0.0), -math.pi, math.radians(1.0))
    return s


class Boom:
    range_cap_m, n_sectors = 2.0, 30

    def __init__(self, exc=None, after=0):
        self.exc, self.after, self.calls = exc, after, 0

    def act(self, obs):
        self.calls += 1
        if self.calls > self.after:
            raise self.exc or PolicyError('non-finite logit')
        return 2


# ---- 008-R14: the policy phase ----

def test_008_R14_policy_commands_come_from_the_action_table_and_report_rl():
    s = session(PolicyInference.stub(1))
    out = s.step(0.0, (0.0, 0.0, 0.0), 0.1, 0.5, RANGES)
    assert out == Command(-0.15, 0.0)
    assert s.strategy == 'rl' and not s.fell_back


def test_008_R14_success_as_soon_as_the_front_is_clear_after_real_motion():
    s = session(PolicyInference.stub(2))
    s.step(0.0, (0, 0, 0), 0.1, 0.5, RANGES)
    out = s.step(0.1, (0, 0, 0.4), 0.45, 0.5, RANGES)               # turned 0.4 rad >= policy_min_turn_rad
    assert isinstance(out, Final) and out.success and out.phase == 'primary' and s.strategy == 'rl'


def test_008_R24_a_clear_front_with_no_policy_step_is_not_success():
    """The simulated box below the laser plane: the front reads clear at once, the robot has not moved."""
    s = session(PolicyInference.stub(2))
    out = s.step(0.0, (0, 0, 0), 0.65, 0.5, RANGES)
    assert isinstance(out, Command) and s.policy_steps == 1 and s.strategy == 'rl'


def test_008_R24_a_clear_front_without_displacement_or_turn_keeps_acting_then_falls_back():
    s = session(PolicyInference.stub(1))                              # reverse: the pose below never changes
    t, outs = 0.0, []
    while t < 1.5:
        outs.append(s.step(t, (0, 0, 0), 0.65, 0.5, RANGES))
        t += 0.1
    assert not any(isinstance(o, Final) for o in outs)                # a frozen robot never "succeeds"
    assert s.fell_back and s.last_phase == 'fallback'                 # primary_budget_s (1.0 s) ended: the sweep runs


@pytest.mark.parametrize('pose', [(0.06, 0.0, 0.0), (0.0, 0.0, -0.35)])
def test_008_R24_displacement_or_heading_change_is_progress(pose):
    s = session(PolicyInference.stub(2))
    s.step(0.0, (0, 0, 0), 0.65, 0.5, RANGES)
    out = s.step(0.1, pose, 0.65, 0.5, RANGES)
    assert isinstance(out, Final) and out.success


def test_008_R24_the_limits_are_validated():
    from dataclasses import replace
    assert any('policy_min_move_m' in p for p in replace(EscapeConfig(), policy_min_move_m=-1.0).validate())


def test_008_R14_budget_end_runs_the_fallback_sweep_and_never_the_policy_again():
    pol = Boom(after=10**6)
    s = session(pol)
    t, yaw, phases = 0.0, 0.0, []
    out = s.step(t, (0, 0, yaw), 0.1, 0.5, RANGES)
    while t < 1.0:
        t += 0.1
        out = s.step(t, (0, 0, yaw), 0.1, 0.5, RANGES)
    assert s.fell_back and s.strategy == 'rl'
    calls = pol.calls
    assert isinstance(out, Command) and out == Command(0.0, 1.0)      # sweep turn left, direction of the event scan
    s.step(t + 0.1, (0, 0, 0.1), 0.1, 0.5, RANGES)
    assert pol.calls == calls


def test_008_R14_session_timeout_still_holds():
    s = session(PolicyInference.stub(1))
    s.start(0.0, EVENT, (0, 0, 0), -math.pi, math.radians(1.0), timeout_s=2.0)
    out = s.step(2.5, (0, 0, 0), 0.1, 0.5, RANGES)
    assert isinstance(out, Final) and not out.success and out.reason == 'timeout'


def test_008_R14_no_odometry_fails_without_a_policy_command():
    s = PolicyEscapeSession(CFG, PolicyInference.stub(1))
    s.start(0.0, EVENT, None, -math.pi, 0.0175)
    out = s.step(0.0, None, 0.1, 0.5, RANGES)
    assert isinstance(out, Final) and not out.success and s.strategy == 'scripted'


def test_008_R14_commands_are_limited_to_the_configured_speeds():
    cfg = EscapeConfig(primary_budget_s=1.0, fallback_budget_s=11.5, default_timeout_s=17.0,
                       max_linear_speed_m_s=0.30, max_angular_speed_rad_s=1.0)
    s = session(PolicyInference.stub(4), cfg)
    out = s.step(0.0, (0, 0, 0), 0.1, 0.5, RANGES)
    assert abs(out.linear) <= 0.30 and abs(out.angular) <= 1.0


# ---- 008-R17: errors abandon the policy phase at once ----

@pytest.mark.parametrize('exc', [PolicyError('non-finite logit'), RuntimeError('boom'), ValueError('x')])
def test_008_R17_inference_error_mid_goal_starts_the_fallback_on_the_same_step(exc):
    lines, log = logs()
    s = session(Boom(exc, after=3), logger=log)
    for k in range(3):
        assert s.step(k * 0.1, (0, 0, 0), 0.1, 0.5, RANGES) == Command(0.0, 1.0)
    out = s.step(0.3, (0, 0, 0), 0.1, 0.5, RANGES)          # fourth call raises
    assert s.fell_back and s.strategy == 'rl'
    assert out == Command(0.0, 1.0)                          # first sweep command, same step
    assert any(level == 'WARN' and 'abandoned' in msg for level, msg in lines)


def test_008_R17_error_on_the_first_step_reports_scripted():
    s = session(Boom(after=0))
    out = s.step(0.0, (0, 0, 0), 0.1, 0.5, RANGES)
    assert s.fell_back and s.strategy == 'scripted' and isinstance(out, Command)


def test_008_R17_non_finite_logit_of_real_weights_abandons_the_policy(tmp_path):
    p = PolicyInference()
    ok, why = p.load(write_weights(tmp_path, overflow_document()))
    assert ok, why
    s = session(p)
    s.step(0.0, (0, 0, 0), 0.1, 0.5, RANGES)
    assert s.fell_back


def test_008_R17_missing_scan_abandons_the_policy():
    s = session(PolicyInference.stub(1))
    s.step(0.0, (0, 0, 0), 0.1, 0.5, None)
    assert s.fell_back


def test_008_R14_fallback_can_succeed_after_the_policy_is_abandoned():
    s = session(Boom(after=0))
    t, yaw, x, out = 0.0, 0.0, 0.0, None
    while t < 12.0:
        front = 3.0 if abs(math.remainder(yaw - math.pi / 2, 2 * math.pi)) < 0.5 else 0.1
        out = s.step(t, (x, 0, yaw), front, 0.5, RANGES)
        if isinstance(out, Final):
            break
        yaw += out.angular * 0.1
        x += out.linear * 0.1
        t += 0.1
    assert isinstance(out, Final) and out.success and out.phase == 'fallback'


# ---- begin_fallback (008-R14) ----

def test_008_R14_begin_fallback_keeps_the_direction_of_the_event_scan():
    script = EscapeScript(CFG)
    script.start(EVENT, (0, 0, 0), -math.pi, math.radians(1.0))
    script.begin_fallback(2.0, (1.0, 1.0, 0.5))
    assert script.state == 'FALLBACK_SWEEP'
    assert script.step(2.0, (1.0, 1.0, 0.5), 0.1, 0.5) == Command(0.0, 1.0)


def test_008_R14_begin_fallback_before_start_is_refused():
    with pytest.raises(RuntimeError):
        EscapeScript(CFG).begin_fallback(0.0, (0, 0, 0))


def test_005_R09_scripted_session_ignores_the_scan_argument():
    s = EscapeSession(CFG)
    s.start(0.0, EVENT, (0, 0, 0), -math.pi, math.radians(1.0))
    assert s.step(0.0, (0, 0, 0), 0.1, 0.5, RANGES) == Command(-0.15, 0.0) and s.strategy == 'scripted'


# ---- 008-R16: the load holder ----

def holder(tmp_path, doc=None, period=10.0, **kw):
    path = write_weights(tmp_path, doc or stub_document(1))
    lines, log = logs()
    return PolicyHolder(path, period, logger=log, **kw), path, lines


def test_008_R16_never_loaded_before_a_mode_message(tmp_path):
    h, _, _ = holder(tmp_path)
    assert h.poll(0.0) == 'skip' and not h.loaded and h.loads == 0


@pytest.mark.parametrize('mode', ['CLEANING', 'AUTODOCKING', 'CHARGING', 'IDLE'])
def test_008_R16_not_loaded_in_other_modes(tmp_path, mode):
    h, _, _ = holder(tmp_path)
    h.on_mode(mode)
    assert h.poll(0.0) == 'skip' and not h.loaded


def test_008_R16_loaded_in_charged_and_not_while_a_goal_runs(tmp_path):
    h, _, _ = holder(tmp_path)
    h.on_mode('CHARGED')
    assert h.poll(0.0, lambda: True) == 'skip' and not h.loaded
    assert h.poll(0.1, lambda: False) == 'load'          # still due after the goal
    assert h.loaded and h.loads == 1 and len(h.sha) == 64


def test_008_R16_a_goal_that_slips_in_during_the_read_discards_the_load(tmp_path):
    h, _, _ = holder(tmp_path)
    h.on_mode('CHARGED')
    calls = iter([False, True])
    assert h.poll(0.0, lambda: next(calls), lock=threading.Lock()) == 'skip'
    assert not h.loaded
    assert h.poll(0.1) == 'load'


def test_008_R16_checks_every_period_and_reloads_only_a_changed_sha(tmp_path):
    h, path, _ = holder(tmp_path, period=10.0)
    h.on_mode('CHARGED')
    assert h.poll(0.0) == 'load'
    first = h.sha
    assert h.poll(5.0) == 'skip'
    assert h.poll(10.5) == 'skip' and h.loads == 1       # period over, sha unchanged
    write_weights(os.path.dirname(path), stub_document(2))
    assert h.poll(15.0) == 'skip'                        # not due yet
    assert h.poll(21.0) == 'load' and h.loads == 2 and h.sha != first


def test_008_R16_leaving_and_entering_charged_makes_a_check_due(tmp_path):
    h, path, _ = holder(tmp_path)
    h.on_mode('CHARGED')
    h.poll(0.0)
    h.on_mode('CLEANING')
    write_weights(os.path.dirname(path), stub_document(3))
    assert h.poll(1.0) == 'skip'
    h.on_mode('CHARGED')
    assert h.poll(1.5) == 'load' and h.loads == 2


def test_008_R16_a_rejected_file_keeps_the_weights_already_loaded(tmp_path):
    h, path, lines = holder(tmp_path)
    h.on_mode('CHARGED')
    h.poll(0.0)
    old, old_sha = h.policy, h.sha
    with open(path, 'w') as f:
        f.write('{not json')
    assert h.poll(11.0) == 'reject'
    assert h.policy is old and h.sha == old_sha and h.rejects == 1 and h.last_reason
    assert any(level == 'WARN' and 'keeping' in msg for level, msg in lines)
    assert h.poll(22.0) == 'reject' and h.rejects == 1   # the same bad file is counted once


def test_008_R15_R16_missing_file_and_empty_path_leave_no_weights(tmp_path):
    h = PolicyHolder(str(tmp_path / 'nope.json'), 10.0)
    h.on_mode('CHARGED')
    assert h.poll(0.0) == 'reject' and not h.loaded and h.rejects == 1
    e = PolicyHolder('', 10.0)
    e.on_mode('CHARGED')
    assert e.poll(0.0) == 'skip' and not e.loaded


def test_008_R13_R16_range_cap_mismatch_is_rejected(tmp_path):
    h, _, _ = holder(tmp_path, expected_range_cap_m=3.0)
    h.on_mode('CHARGED')
    assert h.poll(0.0) == 'reject' and 'range_cap_m' in h.last_reason


# ---- 008-R17: a start pose the observation builder refuses ----

def test_008_R17_non_finite_start_pose_runs_the_fallback():
    out, log = logs()
    s = PolicyEscapeSession(CFG, PolicyInference.stub(1), logger=log)
    s.start(0.0, EVENT, (math.nan, 0.0, 0.0), -math.pi, math.radians(1.0))
    command = s.step(0.0, (0.0, 0.0, 0.0), 0.1, 0.5, RANGES)
    assert command == Command(0.0, 1.0)                          # the sweep, never the policy action (reverse)
    assert s.fell_back and s.strategy == 'scripted' and s.last_phase == 'fallback' and s.policy_steps == 0
    assert any(level == 'WARN' and 'observation reset failed' in msg for level, msg in out)


def test_008_R17_non_finite_start_pose_does_not_succeed_through_a_clear_front():
    s = session(PolicyInference.stub(1))
    s.start(0.0, EVENT, (0.0, math.inf, 0.0), -math.pi, math.radians(1.0))
    assert isinstance(s.step(0.0, (0.0, 0.0, 0.0), 3.0, 0.5, RANGES), Command)
    assert s.fell_back and s.strategy == 'scripted'


# ---- 008-R18: what the telemetry reports ----

def test_008_R18_last_phase_and_steps_follow_the_goal():
    stats = PolicyStats()
    assert stats.values(PolicyHolder())['last_phase'] == 'none'
    s = session(PolicyInference.stub(1))
    s.step(0.0, (0, 0, 0), 0.1, 0.5, RANGES)
    s.step(0.1, (0, 0, 0), 0.1, 0.5, RANGES)
    stats.note(s)
    values = stats.values(PolicyHolder())
    assert values['last_phase'] == 'policy' and values['policy_steps_last_goal'] == 2
    s.step(1.5, (0, 0, 0), 0.1, 0.5, RANGES)                      # primary budget used up
    stats.note(s)
    assert stats.last_phase == 'fallback' and stats.fallbacks == 1
    stats.note(EscapeSession(CFG))
    values = stats.values(PolicyHolder())
    assert values['last_phase'] == 'scripted' and values['policy_steps_last_goal'] == 0


def test_008_R18_holder_reports_sha_and_run_id(tmp_path):
    holder = PolicyHolder(write_weights(tmp_path, stub_document(2, 'run-7')))
    assert holder.run_id == ''
    holder.on_mode('CHARGED')
    assert holder.poll(0.0) == 'load'
    values = PolicyStats().values(holder)
    assert values['policy_run_id'] == 'run-7' and values['policy_sha256'] == holder.sha[:12]
    assert 'policy_sha' not in values


# ---- 008-R13: numbers too large for a float reject the file ----

@pytest.mark.parametrize('field', ['range_cap_m', 'weights', 'bias'])
def test_008_R13_overflowing_integer_is_a_rejected_file(tmp_path, field):
    document = stub_document(2)
    if field == 'range_cap_m':
        document['range_cap_m'] = 10 ** 400
    elif field == 'weights':
        document['layers'][0]['W'][0][0] = 10 ** 400
    else:
        document['layers'][0]['b'][0] = 10 ** 400
    ok, reason = PolicyInference().load(write_weights(tmp_path, document))
    assert not ok and reason


def test_008_R16_the_file_is_not_hashed_while_a_goal_runs(tmp_path, monkeypatch):
    hashed = []
    monkeypatch.setattr(policy_loader, '_file_sha', hashed.append)
    holder = PolicyHolder(write_weights(tmp_path, stub_document(2)))
    holder.on_mode('CHARGED')
    assert holder.poll(0.0, goal_running=lambda: True) == 'skip' and hashed == []
