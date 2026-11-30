"""The kinematic fake world of the conformance runs (spec 012-R15; the beam law is the one of 012-R31)."""
import math

import pytest

from vacuum_dock.core.beacon_pose import BeaconPoseEstimator
from vacuum_dock.core.dock_world import DockWorld
from vacuum_sim_bridge.dock_profile import DockProfile


def test_012_R15_a_command_moves_the_robot_and_expires():
    world = DockWorld(DockProfile(), (-1.0, 0.0, 0.0))
    world.command(0.2, 0.0, now=0.0)
    world.step(0.1, now=0.1)
    assert world.pose == pytest.approx((-0.98, 0.0, 0.0))
    world.step(0.1, now=5.0)                      # no command for longer than the timeout: the robot stops
    assert world.pose == pytest.approx((-0.98, 0.0, 0.0))


def test_012_R15_turning_wraps_the_heading_and_speeds_are_recorded():
    world = DockWorld(DockProfile(), (0.0, 0.0, math.pi - 0.01))
    world.command(-0.1, 0.5, now=0.0)
    world.step(0.1, now=0.1)
    assert world.pose[2] == pytest.approx(-math.pi + 0.04)
    assert (world.max_linear, world.max_angular) == (0.1, 0.5)


@pytest.mark.parametrize('pose', [(-1.0, 0.0, 0.0), (-0.6, 0.03, 0.1), (0.0, 0.0, 0.0)])
def test_012_R31_the_beam_reading_inverts_back_to_the_docked_base(pose):
    dock = DockProfile()
    strength, angle = DockWorld(dock, pose).beam()
    assert strength > 0.0
    assert BeaconPoseEstimator(dock).estimate(strength, angle, pose) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)


@pytest.mark.parametrize('pose', [(-1.0, 1.0, 0.0), (-3.0, 0.0, 0.0), (1.0, 0.0, math.pi)])
def test_012_R35_outside_the_wedge_or_the_range_there_is_no_beam(pose):
    assert DockWorld(DockProfile(), pose).beam() == (0.0, 0.0)


def test_012_R16_charging_starts_before_contact():
    assert not DockWorld(DockProfile(), (-1.0, 0.0, 0.0)).charging()
    assert DockWorld(DockProfile(), (-0.3, 0.0, 0.0)).charging()


def test_012_R12_a_blocked_robot_records_the_command_but_does_not_move():
    world = DockWorld(DockProfile(), (0.0, 0.0, 0.0))
    world.blocked = True
    world.command(-0.2, 0.0, now=0.0)
    world.step(0.1, now=0.1)
    assert world.pose == (0.0, 0.0, 0.0) and world.max_linear == 0.2


def test_012_R10_a_dead_beacon_reads_zero_even_inside_the_wedge():
    world = DockWorld(DockProfile(), (-1.0, 0.0, 0.0))
    world.beacon_on = False
    assert world.beam() == (0.0, 0.0)
