"""Kinematic fake world around the charging base, for the conformance runs without a simulator (spec 012-R15, R73).

Pure Python, no ROS: a planar robot driven by (v, w) commands, the course beacon seen by the docking sensor and the
early charging flip of IA368II (012-R16). The caller supplies the time and publishes whatever it needs.
"""
import math
import threading
from typing import Tuple

from vacuum_dock.core.beacon_pose import Pose
from vacuum_sim_bridge.dock_profile import DockProfile, wrap_angle

COMMAND_TIMEOUT_S = 0.5
CHARGE_DISTANCE_M = 0.4


class DockWorld:
    def __init__(self, dock: DockProfile, pose: Pose):
        self._dock = dock
        self._lock = threading.RLock()  # a teleport (`pose = ...`) must not be overwritten by a step in progress
        self.pose = pose
        self.blocked = False             # an obstacle holds the robot: commands arrive, nothing moves
        self.beacon_on = True            # off: the charging base is dead and the signal reads 0.0
        self.max_linear = 0.0
        self.max_angular = 0.0
        self._command = (0.0, 0.0)
        self._command_time = float('-inf')

    @property
    def pose(self) -> Pose:
        return self._pose

    @pose.setter
    def pose(self, value: Pose) -> None:
        with self._lock:
            self._pose = value

    def command(self, linear: float, angular: float, now: float) -> None:
        self._command, self._command_time = (linear, angular), now
        self.max_linear = max(self.max_linear, abs(linear))
        self.max_angular = max(self.max_angular, abs(angular))

    def step(self, dt: float, now: float) -> None:
        if self.blocked or now - self._command_time > COMMAND_TIMEOUT_S:
            return
        linear, angular = self._command
        with self._lock:
            x, y, yaw = self.pose
            self.pose = (x + linear * math.cos(yaw) * dt, y + linear * math.sin(yaw) * dt,
                         wrap_angle(yaw + angular * dt))

    def beam(self) -> Tuple[float, float]:
        """(strength, relative angle) at the docking sensor; (0.0, 0.0) outside the wedge or the range."""
        dock = self._dock
        x, y, yaw = self.pose
        dx = dock.x - (x + dock.sensor_forward_m * math.cos(yaw))
        dy = dock.y - (y + dock.sensor_forward_m * math.sin(yaw))
        distance = math.hypot(dx, dy)
        off_axis = abs(wrap_angle(math.atan2(-dy, -dx) - dock.yaw))
        if not self.beacon_on or distance >= dock.beam_range_m or off_axis > math.radians(dock.beam_half_angle_deg):
            return (0.0, 0.0)
        return (1.0 - distance / dock.beam_range_m, wrap_angle(math.atan2(dy, dx) - yaw))

    def distance_to(self, target: Pose) -> float:
        return math.hypot(self.pose[0] - target[0], self.pose[1] - target[1])

    def charging(self) -> bool:
        dock = self._dock
        return self.distance_to((dock.docked_base_x, dock.docked_base_y, 0.0)) < CHARGE_DISTANCE_M
