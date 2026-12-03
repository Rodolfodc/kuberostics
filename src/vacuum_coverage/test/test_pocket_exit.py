"""Pocket exit (spec 012-R81): the escape fallback started at once with its own advance distance. No ROS."""
import dataclasses
import math

import pytest

from vacuum_coverage.core.escape_script import EscapeConfig
from vacuum_coverage.core.escape_session import Final, PocketExitSession

DT = 0.05
A_MIN, A_INC = -math.pi, math.radians(1.0)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def drive(session, front_of_yaw, max_s=40.0):
    """Closed loop: the robot integrates the commands; `front_of_yaw(yaw)` is the front clearance it would read."""
    x = y = yaw = t = 0.0
    log = []
    while t < max_s:
        out = session.step(t, (x, y, yaw), front_of_yaw(yaw), None)
        if isinstance(out, Final):
            return out, (x, y, yaw), t, log
        yaw = wrap(yaw + out.angular * DT)
        x += out.linear * math.cos(yaw) * DT
        y += out.linear * math.sin(yaw) * DT
        log.append(out)
        t += DT
    raise AssertionError('no final')


def opening_behind(yaw):
    """A pocket opening centred on heading pi: 3 m clear within +-0.3 rad of it, walls at 0.3 m elsewhere."""
    return 3.0 if abs(wrap(yaw - math.pi)) < 0.3 else 0.3


def started(config=None, timeout=0.0):
    s = PocketExitSession(config or EscapeConfig())
    s.start(0.0, [], (0.0, 0.0, 0.0), A_MIN, A_INC, timeout_s=timeout)
    return s


def test_012_R81_faces_the_opening_and_advances_the_exit_distance():
    final, (x, y, yaw), t, _ = drive(started(), opening_behind)
    assert final.success, final.reason
    assert abs(wrap(yaw - math.pi)) < 0.3                      # it faces the opening, not a fixed heading
    assert math.hypot(x, y) == pytest.approx(EscapeConfig().pocket_exit_m, abs=0.05)
    assert t <= EscapeConfig().pocket_exit_budget_s            # inside the budget it advertises


def test_012_R81_never_reverses_and_starts_with_the_sweep_not_the_primary_phase():
    s = started()
    _, _, _, log = drive(s, opening_behind)
    assert all(c.linear >= 0.0 for c in log)
    assert log[0].linear == 0.0 and log[0].angular != 0.0      # turning in place first (no 0.2 m reverse)


def test_012_R81_uses_the_configured_distance():
    cfg = dataclasses.replace(EscapeConfig(), pocket_exit_m=0.5)
    final, (x, y, _), _, _ = drive(started(cfg), opening_behind)
    assert final.success and math.hypot(x, y) == pytest.approx(0.5, abs=0.05)


def test_012_R81_an_obstacle_in_the_way_ends_the_goal_without_success():
    """The opening is seen during the sweep, then the advance reads 0.1 m (below front_stop_m)."""
    s = started()
    t, yaw, out = 0.0, 0.0, None
    swept = False
    while t < 40.0:
        facing = abs(wrap(yaw - math.pi)) < 0.3
        swept = swept or s.snapshot()['state'] == 'FALLBACK_ADVANCE'
        out = s.step(t, (0.0, 0.0, yaw), (EscapeConfig().front_stop_m - 0.05) if swept else (3.0 if facing else 0.3), None)
        if isinstance(out, Final):
            break
        yaw = wrap(yaw + out.angular * DT)
        t += DT
    assert isinstance(out, Final) and not out.success and 'blocked' in out.reason


def test_012_R81_the_goal_timeout_still_bounds_a_robot_that_does_not_move():
    s = started(timeout=3.0)
    t = 0.0
    out = None
    while t < 10.0:
        out = s.step(t, (0.0, 0.0, 0.0), 0.1, None)
        if isinstance(out, Final):
            break
        t += DT
    assert isinstance(out, Final) and out.reason == 'timeout' and 2.9 <= t <= 3.2


def test_012_R81_default_exit_fits_its_budget_and_a_too_small_budget_is_refused():
    assert EscapeConfig().validate() == []
    bad = dataclasses.replace(EscapeConfig(), pocket_exit_budget_s=5.0).validate()
    assert any('pocket exit worst case' in p for p in bad)
    assert any('pocket_exit_m' in p for p in dataclasses.replace(EscapeConfig(), pocket_exit_m=0.0).validate())
