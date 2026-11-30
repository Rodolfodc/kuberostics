"""Wheel mapping. Basis: spec 000 D-03/D-06 (cmd_vel is unstamped Twist), robot_report.txt (caps, separation).
Requirement: 001-R23."""
import math

from vacuum_sim_bridge.profile import RobotProfile
from vacuum_sim_bridge.wheel_core import WheelCommandCore

P = RobotProfile()


def test_forward_and_counter_clockwise_turn():
    c = WheelCommandCore(P)
    c.command(0.2, 0.0, now=0.0)
    assert c.output(0.0) == (0.2, 0.2)
    c.command(0.0, 1.0, now=0.0)
    left, right = c.output(0.0)
    assert math.isclose(left, -0.1) and math.isclose(right, 0.1)      # separation 0.20, CCW: right faster


def test_clamped_to_the_controller_caps():
    c = WheelCommandCore(P)
    c.command(5.0, 0.0, now=0.0)
    assert c.output(0.0) == (0.5, 0.5)
    c.command(0.0, -50.0, now=0.0)
    left, right = c.output(0.0)
    assert math.isclose(right, -P.max_angular * 0.1) and math.isclose(left, P.max_angular * 0.1)


def test_command_expires_and_nothing_is_driven_before_the_first_command():
    c = WheelCommandCore(P)
    assert c.output(0.0) == (0.0, 0.0)
    c.command(0.3, 0.0, now=10.0)
    assert c.output(10.0 + P.cmd_timeout) == (0.3, 0.3)
    assert c.output(10.0 + P.cmd_timeout + 0.01) == (0.0, 0.0)


def test_non_finite_command_stops_the_robot():
    c = WheelCommandCore(P)
    c.command(float('nan'), 0.0, now=0.0)
    assert c.output(0.0) == (0.0, 0.0)


# ---- 011-R03: drive_mode joints (T1101) ----
import math
from dataclasses import replace

import pytest

from vacuum_sim_bridge.profile import RobotProfile
from vacuum_sim_bridge.wheel_core import WheelCommandCore, joint_velocities


def test_011_R03_default_drive_mode_is_signals():
    assert RobotProfile().drive_mode == 'signals'


def test_011_R03_joint_velocity_is_joint_sign_times_speed_over_radius():
    p = replace(RobotProfile(), wheel_radius=0.0975, joint_sign=1.0)
    assert joint_velocities(0.195, -0.0975, p) == pytest.approx((2.0, -1.0))
    q = replace(p, joint_sign=-1.0)                     # the myRobot sign: forward is a negative joint velocity
    assert joint_velocities(0.195, 0.0, q) == pytest.approx((-2.0, 0.0))


def test_011_R03_joints_keep_caps_split_and_timeout_of_the_core():
    p = replace(RobotProfile(), wheel_radius=0.0975, wheel_separation=0.331, joint_sign=1.0, drive_mode='joints')
    core = WheelCommandCore(p)
    core.command(5.0, 0.0, now=0.0)                      # clamped to max_linear 0.5
    assert joint_velocities(*core.output(0.1), p) == pytest.approx((0.5 / 0.0975, 0.5 / 0.0975))
    core.command(0.2, 1.0, now=1.0)
    left, right = core.output(1.1)
    assert (left, right) == pytest.approx((0.2 - 0.1655, 0.2 + 0.1655))
    assert joint_velocities(*core.output(1.0 + p.cmd_timeout + 0.01), p) == (0.0, 0.0)   # timeout zeroing
