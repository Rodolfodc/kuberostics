"""Slow-simulator scaling of escape_server and stuck_detector (pure helpers and launch argument).

Requirements: 005-R12 (goal timeout and budgets), 005-R11 c (the configuration must stay valid), 005-R02 (the sample
window of the stuck detector). The live observation behind it: at a real time factor of about 0.19 the default
escape budgets (5 + 11.5 s, 17 s) failed and the detector logged "window reset: sample gap" on 224 of 226 s because
odometry and laser arrived every 0.52 s against max_sample_gap_s 0.5.
"""
import importlib.util
import pathlib

import pytest
import yaml

from vacuum_coverage.core.escape_script import EscapeConfig
from vacuum_coverage.core.slowdown import (
    ESCAPE_WALL_CLOCK_PARAMS, STUCK_WALL_CLOCK_PARAMS, escape_defaults, scaled_escape_params, scaled_stuck_params,
    stuck_defaults)
from vacuum_coverage.core.stuck_core import StuckCore

LAUNCH = pathlib.Path(__file__).resolve().parent.parent / 'launch' / 'stuck_escape.launch.py'


@pytest.mark.parametrize('helper', [scaled_escape_params, scaled_stuck_params])
@pytest.mark.parametrize('value', ['0', '-1', 'nan', 'inf', 'x', None, '0.5', 0.99])
def test_005_R12_invalid_factors_are_rejected(helper, value):
    with pytest.raises(ValueError):
        helper(value)


@pytest.mark.parametrize('helper', [scaled_escape_params, scaled_stuck_params])
def test_005_R12_factor_one_overrides_nothing(helper):
    assert helper('1.0') == {}
    assert helper(1) == {}


def test_005_R12_escape_budgets_scale_from_the_config_defaults():
    got = scaled_escape_params('6')
    assert set(got) == set(ESCAPE_WALL_CLOCK_PARAMS)
    assert got['primary_budget_s'] == 5.0 * 6
    assert got['fallback_budget_s'] == 11.5 * 6
    assert got['default_timeout_s'] == 17.0 * 6


@pytest.mark.parametrize('factor', [1.5, 2, 6, 11])
def test_005_R11_scaled_escape_budgets_still_validate(factor):
    config = EscapeConfig(**{k: v for k, v in scaled_escape_params(factor).items() if hasattr(EscapeConfig, k)})
    assert config.validate() == []


def test_005_R12_escape_defaults_agree_with_the_node():
    pytest.importorskip('vacuum_interfaces')
    from vacuum_coverage.escape_server_node import DEFAULTS
    for name, value in escape_defaults().items():
        if name in DEFAULTS:
            assert DEFAULTS[name] == value


def test_005_R02_stuck_limits_scale_from_the_core_defaults():
    got = scaled_stuck_params('6')
    assert set(got) == set(STUCK_WALL_CLOCK_PARAMS)
    assert got['max_sample_gap_s'] == 0.5 * 6
    assert got['window_s'] == 3.0 * 6
    assert got['cooldown_s'] == 5.0 * 6
    assert got['scan_max_age_s'] == 0.5 * 6
    assert 'cmd_timeout_s' not in got          # the command comes from wall-clock publishers


def test_005_R02_scaled_stuck_limits_build_a_core_and_accept_the_slow_sample_period():
    params = scaled_stuck_params(6)
    core = StuckCore(**{k: v for k, v in params.items() if k != 'scan_max_age_s'})
    assert core.max_sample_gap_s == pytest.approx(3.0)       # a 0.52 s sample period no longer resets the window
    assert 0.52 < core.max_sample_gap_s


def test_005_R02_stuck_defaults_agree_with_the_node():
    pytest.importorskip('rclpy')
    from vacuum_coverage.core.slowdown import STUCK_SCAN_MAX_AGE_S
    assert stuck_defaults()['scan_max_age_s'] == 0.5
    assert STUCK_SCAN_MAX_AGE_S == 0.5


def load_launch():
    spec = importlib.util.spec_from_file_location('stuck_escape_launch_slow', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def node_parameters(factor):
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    from launch_ros.actions import LifecycleNode
    context = LaunchContext()
    context.launch_configurations.update({'autostart': 'true', 'sim_slowdown': factor,
                                          'strategy': 'scripted', 'policy_path': ''})
    nodes = [a for a in load_launch().generate_launch_description().entities if isinstance(a, LifecycleNode)]

    def text(v):
        if isinstance(v, tuple):
            return yaml.safe_load(perform_substitutions(context, list(v)))
        if hasattr(v, 'value'):                     # ParameterValue
            return yaml.safe_load(perform_substitutions(context, list(v.value))) if isinstance(v.value, (tuple, list)) \
                else v.value
        return v

    def read(node):
        raw = getattr(node, '_Node__parameters', None) or []
        return {text(k): text(v) for d in raw for k, v in d.items()}
    return {str(n._Node__node_name): read(n) for n in nodes}


def test_005_R12_launch_keeps_the_defaults_at_factor_one():
    got = node_parameters('1.0')
    assert got['stuck_detector'] == stuck_defaults()
    escape = dict(got['escape_server'])
    assert escape.pop('strategy') == 'scripted'     # the policy arguments keep their scripted defaults (008-R14)
    assert not escape.pop('policy_path')
    assert escape == {'outcome': 'auto', **escape_defaults()}


def test_005_R12_launch_passes_scaled_budgets_for_a_slow_simulator():
    got = node_parameters('6')
    assert got['stuck_detector']['max_sample_gap_s'] == 3.0
    escape = got['escape_server']
    assert escape['outcome'] == 'auto'
    assert escape['default_timeout_s'] == 17.0 * 6


def test_012_R81_launch_scales_the_pocket_exit_budget_with_the_slowdown():
    assert node_parameters('11')['escape_server']['pocket_exit_budget_s'] == 20.0 * 11


def test_005_R12_launch_fails_on_an_invalid_factor():
    with pytest.raises(ValueError):
        node_parameters('0')
