"""Slow-simulator scaling of the wall-clock timeouts of the supervisor (pure Python, no ROS imports).

See vacuum_coverage/core/slowdown.py for the reason (simulator far below real time, use_sim_time false). The launch
argument `sim_slowdown:=<factor>` (default 1.0: no parameter is overridden) multiplies `escape_timeout_s` (001-R09):
it bounds the whole Escape goal and is passed to escape_server as the goal timeout, so it must grow with the
escape budgets of vacuum_coverage (primary 5 s + fallback 11.5 s, below 20 s) or a valid escape is cut short.

Left unscaled on purpose, each judged:
- escape_server_wait_s: discovery of the action server (DDS, wall clock), unrelated to the simulator speed.
- feedback_stale_s, nav_cancel_s: feedback of cover_room comes from a wall-clock timer of the server (1 Hz) and the
  Nav2 cancel is a wall-clock round trip; neither depends on the simulator.
- dock_request_timeout_s: how long to wait for the IA368II behaviour server to answer the dock request, a wall-clock
  message round trip, not the docking drive itself.
- publish_rate_hz, telemetry_rate_hz: rates of this node.
"""
import math
from typing import Any, Dict

ESCAPE_TIMEOUT_S = 20.0          # 001-R09 default; the node declares its parameter from this constant
WALL_CLOCK_PARAMS = {'escape_timeout_s': ESCAPE_TIMEOUT_S}


def parse_factor(value: Any) -> float:
    """`sim_slowdown` as a float; must be finite and >= 1.0 (1.0 = real time; the escape budgets it must stay
    above cannot shrink, see vacuum_coverage.core.slowdown.parse_budget_factor)."""
    try:
        factor = float(value)
    except (TypeError, ValueError):
        raise ValueError(f'sim_slowdown must be a number, got {value!r}') from None
    if not math.isfinite(factor) or factor <= 0.0:
        raise ValueError(f'sim_slowdown must be finite and > 0, got {value!r}')
    if factor < 1.0:
        raise ValueError(f'sim_slowdown must be >= 1.0 for the escape timeout, got {value!r}')
    return factor


def scaled_timeout_params(factor: Any) -> Dict[str, float]:
    """Parameter overrides for the supervisor: {} for factor 1.0, else every wall-clock timeout times `factor`."""
    factor = parse_factor(factor)
    if factor == 1.0:
        return {}
    return {name: value * factor for name, value in WALL_CLOCK_PARAMS.items()}


# Spec 012-R55, R59: wall-clock bounds of the docking goals (the drive itself is slow with the simulator).
DOCK_WALL_CLOCK_PARAMS = {'dock_server_wait_s': 10.0, 'undock_timeout_s': 60.0, 'dock_feedback_stale_s': 10.0,
                           'pocket_exit_timeout_s': 30.0,
                           'undock_retry_delay_s': 3.0, 'dock_redock_cooldown_s': 60.0,   # 012-R82, R84
                           'explore_client_recreate_s': 10.0}   # 005-R34 spirit: client recreation, wall clock


def scaled_dock_params(factor: Any) -> Dict[str, float]:
    """Overrides for the supervisor dock bounds: {} for factor 1.0, else each one times `factor`."""
    factor = parse_factor(factor)
    if factor == 1.0:
        return {}
    return {name: value * factor for name, value in DOCK_WALL_CLOCK_PARAMS.items()}
