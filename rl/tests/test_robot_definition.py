"""robot.yaml must agree with the simulator profile (read-only) and with the shared escape modules (008-R02, R03, R08, R09)."""
import importlib.util
import math
import sys
from pathlib import Path

import pytest

from escape_rl.robot import load_robot

REPO = Path(__file__).resolve().parents[2]
PROFILE = REPO / 'src' / 'vacuum_sim_bridge' / 'vacuum_sim_bridge' / 'profile.py'


@pytest.fixture(scope='module')
def profile():
    """Load profile.py by path (importing the package could pull in ROS) and return a default RobotProfile."""
    spec = importlib.util.spec_from_file_location('sim_bridge_profile', PROFILE)
    mod = importlib.util.module_from_spec(spec)
    sys.modules['sim_bridge_profile'] = mod
    spec.loader.exec_module(mod)
    return mod.RobotProfile()


@pytest.fixture(scope='module')
def robot():
    return load_robot()


def test_drive_matches_profile(robot, profile):
    assert robot.wheel_radius_m == pytest.approx(profile.wheel_radius)
    assert robot.wheel_separation_m == pytest.approx(profile.wheel_separation)
    assert robot.axle_offset_x_m == pytest.approx(profile.axle_offset_x)
    assert robot.max_linear_m_s == pytest.approx(profile.max_linear)
    assert robot.max_angular_rad_s == pytest.approx(profile.max_angular)
    assert robot.command_timeout_s == pytest.approx(profile.cmd_timeout)


def test_laser_matches_profile(robot, profile):
    assert robot.n_beams == profile.scan_num_beams == 452
    assert robot.angle_min_rad == pytest.approx(profile.scan_angle_min, abs=1e-12)
    assert robot.angle_increment_rad == pytest.approx(profile.scan_angle_increment, abs=1e-12)
    assert robot.range_min_m == pytest.approx(profile.scan_range_min)
    assert robot.range_max_m == pytest.approx(profile.scan_range_max)
    assert tuple(robot.laser_xyz_m) == pytest.approx(tuple(profile.laser_xyz))
    last = robot.angle_min_rad + (robot.n_beams - 1) * robot.angle_increment_rad
    assert math.degrees(last) == pytest.approx(90.4, abs=1e-6)


def test_footprint_is_a_disc_on_the_axle_by_default(robot):
    assert robot.footprint_radius_m == pytest.approx(0.18)
    assert robot.footprint_offset_x_m == pytest.approx(robot.axle_offset_x_m)


def test_observation_and_actions_match_shared_module(robot):
    from vacuum_coverage.core import escape_policy as ep
    assert robot.n_sectors == ep.N_SECTORS
    assert robot.range_cap_m == pytest.approx(ep.RANGE_CAP_M)
    assert robot.rate_hz == pytest.approx(ep.PUBLISH_RATE_HZ)
    assert robot.action_v_m_s == pytest.approx(ep.REVERSE_SPEED_M_S)
    assert robot.action_w_rad_s == pytest.approx(ep.TURN_SPEED_RAD_S)
    assert len(robot.action_table) == ep.N_ACTIONS
    for mine, theirs in zip(robot.action_table, ep.ACTIONS):
        assert mine == pytest.approx(theirs)


def test_escape_numbers_match_script_config(robot):
    from vacuum_coverage.core.escape_script import EscapeConfig
    c = EscapeConfig()
    assert robot.front_clearance_m == pytest.approx(c.front_clearance_m)
    assert robot.primary_budget_s == pytest.approx(c.primary_budget_s)
    assert robot.fallback_budget_s == pytest.approx(c.fallback_budget_s)
    assert robot.action_v_m_s == pytest.approx(c.reverse_speed_m_s)
    assert robot.action_w_rad_s == pytest.approx(c.turn_speed_rad_s)


def test_action_speeds_inside_the_drive_caps(robot):
    for v, w in robot.action_table:
        assert abs(v) <= robot.max_linear_m_s and abs(w) <= robot.max_angular_rad_s


def test_substeps_divide_the_control_period(robot):
    assert robot.n_substeps == 10 and robot.dt == pytest.approx(0.1)
