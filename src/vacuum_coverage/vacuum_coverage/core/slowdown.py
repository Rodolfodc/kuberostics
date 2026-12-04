"""Slow-simulator scaling of the wall-clock timeouts of coverage_server (pure Python, no ROS imports).

See vacuum_bringup/slowdown.py for the reason (simulator at about 0.09x real time, use_sim_time false). The launch
argument `sim_slowdown:=<factor>` (default 1.0: no parameter is overridden, the node defaults apply) multiplies
`waypoint_timeout_s`, `coverage_timeout_s` and `resume_window_s` by the factor. The defaults come from
CoverageConfig, the single source of truth, so nothing is duplicated.
"""
import dataclasses
import inspect
import math
from typing import Any, Dict

from .coverage_run import CoverageConfig
from .escape_script import EscapeConfig
from .stuck_core import StuckCore

WALL_CLOCK_PARAMS = ('coverage_timeout_s', 'waypoint_timeout_s', 'resume_window_s')

# escape_server: every budget and freshness limit is measured on the wall clock (005-R12). The sum
# primary + fallback stays below default_timeout_s because all scale together; the fallback worst case (a motion at
# fixed speeds) fits better, not worse, for a factor >= 1. The sensor freshness limits (odom_max_age_s, odom_grace_s,
# scan_max_age_s) and the pocket exit budget are wall clock too, so they scale like the budgets.
ESCAPE_WALL_CLOCK_PARAMS = ('primary_budget_s', 'fallback_budget_s', 'default_timeout_s', 'pocket_exit_budget_s',
                            'odom_max_age_s', 'odom_grace_s', 'scan_max_age_s')

# stuck_detector: the sampling window and the gaps between samples are measured on the wall clock while the robot
# moves at the simulator's speed. Not scaled on purpose: cmd_timeout_s (the command comes from wall-clock
# publishers, not from the simulator) and the thresholds in metres and radians.
STUCK_WALL_CLOCK_PARAMS = ('window_s', 'cooldown_s', 'max_sample_gap_s', 'scan_max_age_s')
STUCK_SCAN_MAX_AGE_S = 0.5      # default of the node parameter scan_max_age_s (not an argument of StuckCore)


def parse_factor(value: Any) -> float:
    """`sim_slowdown` as a float; must be finite and > 0 (1.0 = real time)."""
    try:
        factor = float(value)
    except (TypeError, ValueError):
        raise ValueError(f'sim_slowdown must be a number, got {value!r}') from None
    if not math.isfinite(factor) or factor <= 0.0:
        raise ValueError(f'sim_slowdown must be finite and > 0, got {value!r}')
    return factor


def parse_budget_factor(value: Any) -> float:
    """`sim_slowdown` for the escape and stuck budgets: like parse_factor but >= 1.0. A smaller factor would shrink
    the budgets below the time the scripted motions need at their fixed speeds (the fallback worst case no longer
    fits), so it is refused at launch instead of failing the node at configure."""
    factor = parse_factor(value)
    if factor < 1.0:
        raise ValueError(f'sim_slowdown must be >= 1.0 for the escape and stuck budgets, got {value!r}')
    return factor


def scaled_timeout_params(factor: Any) -> Dict[str, float]:
    """Parameter overrides for coverage_server: {} for factor 1.0, else every wall-clock timeout times `factor`."""
    factor = parse_factor(factor)
    if factor == 1.0:
        return {}
    defaults = {f.name: f.default for f in dataclasses.fields(CoverageConfig)}
    return {name: float(defaults[name]) * factor for name in WALL_CLOCK_PARAMS}


def escape_defaults() -> Dict[str, float]:
    """Defaults of the wall-clock parameters of escape_server (EscapeConfig)."""
    config = {f.name: f.default for f in dataclasses.fields(EscapeConfig)}
    return {name: float(config[name]) for name in ESCAPE_WALL_CLOCK_PARAMS}


def stuck_defaults() -> Dict[str, float]:
    """Defaults of the wall-clock parameters of stuck_detector (StuckCore plus the node's scan age)."""
    signature = inspect.signature(StuckCore.__init__).parameters
    values = {name: signature[name].default for name in STUCK_WALL_CLOCK_PARAMS if name in signature}
    values['scan_max_age_s'] = STUCK_SCAN_MAX_AGE_S
    return {name: float(values[name]) for name in STUCK_WALL_CLOCK_PARAMS}


def scaled_escape_params(factor: Any) -> Dict[str, float]:
    """Parameter overrides for escape_server: {} for factor 1.0, else every wall-clock budget times `factor`."""
    factor = parse_budget_factor(factor)
    if factor == 1.0:
        return {}
    return {name: value * factor for name, value in escape_defaults().items()}


def scaled_stuck_params(factor: Any) -> Dict[str, float]:
    """Parameter overrides for stuck_detector: {} for factor 1.0, else the window and sample limits times `factor`."""
    factor = parse_budget_factor(factor)
    if factor == 1.0:
        return {}
    return {name: value * factor for name, value in stuck_defaults().items()}
