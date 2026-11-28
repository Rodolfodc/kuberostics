"""Slow-simulator scaling of the supervisor escape_timeout_s (pure helper). Requirement: 001-R09 (escape_timeout_s,
default 20 s). The escape goal timeout is the supervisor's, so it must grow with the escape budgets of the server."""
import pytest

from vacuum_supervisor.slowdown import ESCAPE_TIMEOUT_S, WALL_CLOCK_PARAMS, parse_factor, scaled_timeout_params


@pytest.mark.parametrize('value', ['0', '-1', 'nan', 'inf', 'x', None, '0.5', 0.99])
def test_001_R09_invalid_factors_are_rejected(value):
    with pytest.raises(ValueError):
        parse_factor(value)
    with pytest.raises(ValueError):
        scaled_timeout_params(value)


def test_001_R09_factor_one_overrides_nothing_and_keeps_the_default():
    assert scaled_timeout_params('1.0') == {}
    assert ESCAPE_TIMEOUT_S == 20.0


def test_001_R09_escape_timeout_scales_with_the_factor():
    assert scaled_timeout_params('6') == {'escape_timeout_s': 120.0}
    assert set(WALL_CLOCK_PARAMS) == {'escape_timeout_s'}


def test_001_R09_the_scaled_timeout_stays_above_the_scaled_escape_budgets():
    pytest.importorskip('vacuum_coverage')
    from vacuum_coverage.core.escape_script import EscapeConfig
    config = EscapeConfig()
    for factor in (1, 3, 6, 11):
        budgets = (config.primary_budget_s + config.fallback_budget_s) * factor
        assert budgets < scaled_timeout_params(factor).get('escape_timeout_s', ESCAPE_TIMEOUT_S)
