"""escape_server with the learned policy (spec 008-R14 to R17), in-process rclpy against the fake world (no
simulator). Weights come from `policy_weights.py` (stub networks written into tmp_path). Every wait polls a condition.
The mode is published from the probe on a timer, as `behaviour_server` does (volatile depth-1 QoS drops a single
message that is sent before discovery)."""
import hashlib
import math
import os
import time

import pytest
from policy_weights import overflow_document, stub_document, write_weights

rclpy = pytest.importorskip('rclpy')

from rclpy.action.client import GoalStatus  # noqa: E402
from rclpy.lifecycle import TransitionCallbackReturn  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from test_stuck_escape_nodes import FAST_FALLBACK, GENTLE_FALLBACK, rig  # noqa: E402,F401  (the rig fixture)
from vacuum_coverage.core.escape_script import EscapeConfig  # noqa: E402
from world_fixtures import QOS, wait_for  # noqa: E402

FAST_CHECK = ('policy_check_period_s', 0.2)


def policy_params(path, **extra):
    return [('strategy', 'policy'), ('policy_path', str(path)), FAST_CHECK] + list(extra.items())


class Mode:
    """Publishes a mode on mode_topic at 10 Hz from the probe node."""

    def __init__(self, r, mode=None):
        self.msg = String()
        self.mode = mode
        self.pub = r.probe.create_publisher(String, '/myRobot/behaviour/mode', QOS)
        r.probe.create_timer(0.1, self._tick)

    def _tick(self):
        if self.mode is not None:
            self.msg.data = self.mode
            self.pub.publish(self.msg)


def telemetry(r, key):
    return r.telemetry.get('escape_server', {}).get(key)


def loaded(r):
    return telemetry(r, 'policy_loaded') == 'true'


def test_008_R24_a_policy_goal_on_a_clear_front_scan_still_commands_motion(rig, tmp_path):
    """The front reads clear from the first scan (a box below the laser plane): the goal must still drive the robot."""
    path = write_weights(tmp_path, stub_document(2))             # always turn left
    r = rig(escape=policy_params(path), world={'door_yaw': 0.0})
    Mode(r, 'CHARGED')
    assert wait_for(lambda: loaded(r), 20.0)
    h = r.send()
    res = r.result(h)
    assert h.status == GoalStatus.STATUS_SUCCEEDED and res.result.success and res.result.strategy == 'rl'
    assert res.result.duration_s > 0.05                          # not the 0.01 s success after 0 steps
    assert any(m.angular.z > 0.0 for _, m in r.world.mux_msgs['escape']) and abs(r.world.yaw) >= 0.3


def test_008_R14_policy_phase_drives_only_mux_escape_and_reports_rl(rig, tmp_path):
    path = write_weights(tmp_path, stub_document(2))             # always turn left
    r = rig(escape=policy_params(path), world={})
    Mode(r, 'CHARGED')
    assert wait_for(lambda: loaded(r), 20.0)
    h = r.send()
    res = r.result(h)
    assert h.status == GoalStatus.STATUS_SUCCEEDED and res.result.success and res.result.strategy == 'rl'
    assert r.world.yaw > 0.5 and all(m.linear.x == 0.0 for _, m in r.world.mux_msgs['escape'])
    assert r.world.total_moving_other_than_escape() == 0 and r.world.cmd_vel_msgs == []
    assert r.world.last('escape').angular.z == 0.0 and r.silent_for('escape')      # brake, then silence (005-R12)
    assert wait_for(lambda: telemetry(r, 'policy_goals') == '1', 10.0)
    assert telemetry(r, 'policy_fallbacks') == '0' and telemetry(r, 'last_strategy') == 'rl'
    assert len(telemetry(r, 'policy_sha256')) == 12


def test_008_R14_R17_policy_that_never_clears_the_front_falls_back_to_the_sweep(rig, tmp_path):
    path = write_weights(tmp_path, stub_document(1))             # reverse only: the front never clears
    r = rig(escape=policy_params(path, **dict(GENTLE_FALLBACK)), world={'door_yaw': math.pi - 0.1})
    Mode(r, 'CHARGED')
    assert wait_for(lambda: loaded(r), 20.0)
    res = r.result(r.send())
    assert res.result.success and res.result.strategy == 'rl'
    assert any(m.linear.x < 0 for _, m in r.world.mux_msgs['escape'])      # policy reversed
    assert any(m.angular.z != 0 for _, m in r.world.mux_msgs['escape'])    # then the sweep turned
    assert wait_for(lambda: telemetry(r, 'policy_fallbacks') == '1', 10.0)


def test_008_R17_non_finite_logit_starts_the_fallback_at_once(rig, tmp_path):
    path = write_weights(tmp_path, overflow_document())
    r = rig(escape=policy_params(path, **dict(FAST_FALLBACK)), world={})
    Mode(r, 'CHARGED')
    assert wait_for(lambda: loaded(r), 20.0)
    res = r.result(r.send())
    assert res.result.success and res.result.strategy == 'scripted'      # failed before any policy command
    assert all(m.linear.x >= 0.0 for _, m in r.world.mux_msgs['escape'])  # it never reversed: sweep, no policy
    assert wait_for(lambda: telemetry(r, 'policy_fallbacks') == '1', 10.0)


def test_008_R15_no_weights_runs_the_scripted_escape(rig, tmp_path, monkeypatch):
    r = rig(escape=policy_params(tmp_path / 'missing.json'), world={})
    warnings = []
    monkeypatch.setattr(r.escape.get_logger(), 'warning', warnings.append)

    def scripted_warnings():
        return [w for w in warnings if 'running the scripted escape' in w]
    Mode(r, 'CHARGED')
    assert wait_for(lambda: telemetry(r, 'policy_rejects') == '1', 20.0)
    res = r.result(r.send())
    assert res.result.success and res.result.strategy == 'scripted'
    assert telemetry(r, 'policy_loaded') == 'false' and telemetry(r, 'policy_goals') == '0'
    assert len(scripted_warnings()) == 1
    r.result(r.send())
    assert len(scripted_warnings()) == 2                              # one WARN per goal


def test_008_R15_empty_policy_path_and_scripted_default_behave_as_spec_005(rig):
    r = rig(escape=[('strategy', 'policy')], world={})
    assert r.result(r.send()).result.strategy == 'scripted'
    assert r.escape._subs and all(s.topic_name != '/myRobot/behaviour/mode' for s in r.escape._subs)


def test_008_R15_scripted_default_reads_no_file_and_has_no_mode_subscription(rig, tmp_path):
    path = write_weights(tmp_path, stub_document(2))
    r = rig(escape=[('policy_path', str(path)), FAST_CHECK], world={})
    Mode(r, 'CHARGED')
    res = r.result(r.send())
    assert res.result.strategy == 'scripted' and telemetry(r, 'policy_loaded') != 'true'
    assert all(s.topic_name != '/myRobot/behaviour/mode' for s in r.escape._subs)


def test_008_R15_strategy_is_ignored_when_outcome_is_not_auto(rig, tmp_path):
    path = write_weights(tmp_path, stub_document(2))
    r = rig(escape=policy_params(path, outcome='succeed', reverse_s=0.2, turn_s=0.2), world={})
    Mode(r, 'CHARGED')
    assert wait_for(lambda: loaded(r), 20.0)
    assert r.result(r.send()).result.strategy == 'scripted'


def test_008_R16_never_loaded_without_a_mode_message_or_outside_charged(rig, tmp_path):
    path = write_weights(tmp_path, stub_document(2))
    r = rig(escape=policy_params(path), world={})
    assert wait_for(lambda: telemetry(r, 'policy_loaded') is not None, 20.0)
    time.sleep(1.0)
    assert telemetry(r, 'policy_loaded') == 'false'                    # no mode message ever received
    mode = Mode(r, 'CLEANING')
    time.sleep(1.0)
    assert telemetry(r, 'policy_loaded') == 'false' and telemetry(r, 'policy_loads') == '0'
    mode.mode = 'CHARGED'
    assert wait_for(lambda: loaded(r), 20.0)


def test_008_R16_a_goal_running_in_charged_blocks_the_load_until_it_ends(rig, tmp_path):
    path = write_weights(tmp_path, stub_document(2))
    r = rig(escape=policy_params(path), world={'always_blocked': True})
    mode = Mode(r, 'CHARGED')
    assert wait_for(lambda: loaded(r), 20.0)
    first = telemetry(r, 'policy_sha256')
    h = r.send(timeout_s=15.0)
    assert wait_for(lambda: r.world.count('escape') > 5, 20.0)
    write_weights(tmp_path, stub_document(3))                          # new weights while the goal runs
    time.sleep(1.0)
    assert telemetry(r, 'policy_sha256') == first and telemetry(r, 'policy_loads') == '1'
    h.cancel_goal_async()
    r.result(h)
    assert wait_for(lambda: telemetry(r, 'policy_loads') == '2' and telemetry(r, 'policy_sha256') != first, 20.0)
    assert mode.mode == 'CHARGED'


def test_008_R16_a_rejected_file_keeps_the_weights_and_counts_the_rejection(rig, tmp_path):
    path = write_weights(tmp_path, stub_document(2))
    r = rig(escape=policy_params(path), world={})
    Mode(r, 'CHARGED')
    assert wait_for(lambda: loaded(r), 20.0)
    sha = telemetry(r, 'policy_sha256')
    with open(path, 'w') as f:
        f.write('{broken')
    assert wait_for(lambda: telemetry(r, 'policy_rejects') == '1', 20.0)
    assert telemetry(r, 'policy_loaded') == 'true' and telemetry(r, 'policy_sha256') == sha
    assert telemetry(r, 'policy_reason') != ''
    assert r.result(r.send()).result.strategy == 'rl'                  # the weights already loaded still drive


def test_008_R14_configure_fails_on_an_unknown_strategy(rig):
    r = rig(escape=[('strategy', 'rl')], world={}, up=False)
    assert r.escape.trigger_configure() == TransitionCallbackReturn.FAILURE
    assert 'strategy must be one of' in r.escape.configure_error


# valid for the 005 script (validate() passes) and still below the policy action table (0.15 m/s, 1.0 rad/s)
BELOW_THE_TABLE = {
    'angular': {'turn_speed_rad_s': 0.9, 'max_angular_speed_rad_s': 0.9, 'fallback_budget_s': 13.0,
                'default_timeout_s': 19.0},
    'linear': {'reverse_speed_m_s': 0.12, 'max_linear_speed_m_s': 0.12, 'fallback_forward_m': 0.2},
}


@pytest.mark.parametrize('limit', sorted(BELOW_THE_TABLE))
def test_008_R14_configure_fails_on_limits_below_the_action_table(rig, limit):
    values = BELOW_THE_TABLE[limit]
    assert EscapeConfig(**values).validate() == []
    r = rig(escape=[('strategy', 'policy'), *values.items()], world={}, up=False)
    assert r.escape.trigger_configure() == TransitionCallbackReturn.FAILURE
    assert 'policy action table' in r.escape.configure_error and 'exceeds the limits' in r.escape.configure_error


def test_008_R16_configure_fails_on_a_non_positive_check_period(rig):
    r = rig(escape=[('strategy', 'policy'), ('policy_check_period_s', 0.0)], world={}, up=False)
    assert r.escape.trigger_configure() == TransitionCallbackReturn.FAILURE
    assert r.escape.configure_error == 'policy_check_period_s must be > 0'


def test_008_R18_telemetry_reports_the_weights_and_the_last_goal(rig, tmp_path):
    path = write_weights(tmp_path, stub_document(2, 'run-18'))
    r = rig(escape=policy_params(path), world={})
    Mode(r, 'CHARGED')
    assert wait_for(lambda: loaded(r), 20.0)
    assert telemetry(r, 'strategy') == 'policy' and telemetry(r, 'policy_run_id') == 'run-18'
    with open(path, 'rb') as f:
        assert telemetry(r, 'policy_sha256') == hashlib.sha256(f.read()).hexdigest()[:12]
    assert telemetry(r, 'policy_loads') == '1' and telemetry(r, 'policy_rejects') == '0'
    assert telemetry(r, 'last_phase') == 'none' and telemetry(r, 'policy_sha') is None
    r.result(r.send())
    assert wait_for(lambda: telemetry(r, 'last_phase') == 'policy', 10.0)
    assert int(telemetry(r, 'policy_steps_last_goal')) > 0


def test_008_R18_telemetry_reports_the_fallback_and_scripted_phases(rig, tmp_path):
    r = rig(escape=policy_params(write_weights(tmp_path, overflow_document()), **dict(FAST_FALLBACK)), world={})
    Mode(r, 'CHARGED')
    assert wait_for(lambda: loaded(r), 20.0)
    r.result(r.send())
    assert wait_for(lambda: telemetry(r, 'last_phase') == 'fallback', 10.0)
    assert telemetry(r, 'policy_steps_last_goal') == '0'
    r2 = rig(escape=[('strategy', 'scripted')], world={})
    r2.result(r2.send())
    assert wait_for(lambda: telemetry(r2, 'last_phase') == 'scripted', 10.0)


def test_008_R16_debug_messages_are_not_logged_as_info(rig, monkeypatch):
    r = rig(escape=[], world={}, up=False)
    seen = []
    logger = r.escape.get_logger()
    for severity in ('debug', 'info'):
        monkeypatch.setattr(logger, severity, lambda message, s=severity: seen.append((s, message)))
    r.escape._log('DEBUG', 'policy check: weights unchanged')
    assert seen == [('debug', 'policy check: weights unchanged')]
