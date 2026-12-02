"""BeaconPoseEstimator (pure). Requirements: 012-R31, R32."""
import math

import pytest

from vacuum_dock.core.beacon_pose import BeaconPoseEstimator
from vacuum_sim_bridge.dock_profile import DockProfile

DOCK = DockProfile()          # docked base (0, 0, 0), beam origin (0.17, 0), beam range 2 m, sensor 0.09 m ahead


def estimator(logs=None):
    return BeaconPoseEstimator(DOCK, logger=(logs.append if logs is not None else None))


def test_012_R31_docked_robot_reads_its_own_pose_back():
    # docked: the sensor is 0.08 m from the beam origin, strength 1 - 0.08/2 = 0.96, bearing 0
    pose = estimator().estimate(0.96, 0.0, (0.0, 0.0, 0.0))
    assert pose == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)


def test_012_R31_robot_in_front_on_the_axis_maps_to_the_docked_base():
    # staging pose (-1, 0, 0): beam origin 1.17 m ahead of the base origin, sensor 1.08 m: strength 1 - 1.08/2
    pose = estimator().estimate(1.0 - 1.08 / 2.0, 0.0, (-1.0, 0.0, 0.0))
    assert pose == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)


def test_012_R31_bearing_rotates_the_range_from_the_robot_heading():
    # robot at (-1, -0.2) heading 0 sees the beam origin (0.17, 0) at the bearing atan2(0.2, 1.17) to the left
    ox, oy = -1.0, -0.2
    sx = ox + DOCK.sensor_forward_m
    d = math.hypot(DOCK.x - sx, DOCK.y - oy)
    angle = math.atan2(DOCK.y - oy, DOCK.x - sx)
    pose = estimator().estimate(1.0 - d / DOCK.beam_range_m, angle, (ox, oy, 0.0))
    assert pose == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)


def test_012_R32_yaw_is_the_profile_yaw_never_derived_from_the_bearing():
    pose = estimator().estimate(0.5, 0.1, (-1.0, 0.0, 0.3))
    assert pose[2] == DOCK.docked_base_yaw


@pytest.mark.parametrize('strength, angle', [(0.0, 0.0), (-0.1, 0.0), (1.01, 0.0), (float('nan'), 0.0),
                                             (0.5, 3.5), (0.5, -3.5), (0.5, float('inf'))])
def test_012_R31_values_outside_the_ranges_are_rejected_with_a_log(strength, angle):
    logs = []
    assert estimator(logs).estimate(strength, angle, (0.0, 0.0, 0.0)) is None
    assert logs and 'rejected' in logs[0]
