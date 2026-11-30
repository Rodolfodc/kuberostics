"""Differential-drive kinematics about the axle centre (008-R02).

Toolbox (D-19): `WheelModel` turns a command and `dt` into body velocities, `integrate` turns a pose and velocities
into a proposed pose. Neither knows about obstacles: the caller applies the contact rule and decides whether the
proposed pose is accepted.

Model: the command `(v, w)` is clipped to the caps of the wheel bridge, scaled by the gains `k_lin` and `k_ang`
(the real robot turns slower than commanded, Q-20), split into left and right wheel speeds, and each wheel follows a
first-order lag of time constant `tau_s`. No command for `command_timeout_s` sets the target to zero.
"""
import math
from typing import Tuple

from escape_rl.robot import RobotDef


class WheelModel:
    def __init__(self, robot: RobotDef, tau_s: float, k_lin: float, k_ang: float):
        if tau_s <= 0.0:
            raise ValueError('tau_s must be positive')
        self.robot, self.tau_s, self.k_lin, self.k_ang = robot, tau_s, k_lin, k_ang
        self.reset()

    def reset(self) -> None:
        self.left = 0.0              # wheel ground speeds, m/s
        self.right = 0.0
        self._cmd = (0.0, 0.0)
        self._age = math.inf         # seconds since the last command: nothing commanded yet

    def command(self, v: float, w: float) -> None:
        r = self.robot
        self._cmd = (max(-r.max_linear_m_s, min(r.max_linear_m_s, v)),
                     max(-r.max_angular_rad_s, min(r.max_angular_rad_s, w)))
        self._age = 0.0

    def advance(self, dt: float) -> Tuple[float, float]:
        """Advances the wheel lag by `dt` and returns the body velocity `(v, w)` for this interval."""
        r = self.robot
        self._age += dt
        v_cmd, w_cmd = self._cmd if self._age <= r.command_timeout_s else (0.0, 0.0)
        vt, wt = self.k_lin * v_cmd, self.k_ang * w_cmd
        half = 0.5 * r.wheel_separation_m
        alpha = 1.0 - math.exp(-dt / self.tau_s)
        self.left += (vt - wt * half - self.left) * alpha
        self.right += (vt + wt * half - self.right) * alpha
        return 0.5 * (self.left + self.right), (self.right - self.left) / r.wheel_separation_m


def integrate(pose: Tuple[float, float, float], v: float, w: float, dt: float) -> Tuple[float, float, float]:
    """Midpoint integration of the axle-centre pose `(x, y, yaw)`."""
    x, y, yaw = pose
    mid = yaw + 0.5 * w * dt
    return x + v * dt * math.cos(mid), y + v * dt * math.sin(mid), yaw + w * dt


def axle_to_base(pose, axle_offset_x_m: float) -> Tuple[float, float, float]:
    """`base_link` pose from the axle-centre pose (base_link is `axle_offset_x_m` behind the axle)."""
    x, y, yaw = pose
    return x - axle_offset_x_m * math.cos(yaw), y - axle_offset_x_m * math.sin(yaw), yaw


def footprint_centre(pose, robot: RobotDef) -> Tuple[float, float]:
    """Centre of the footprint disc for an axle-centre pose."""
    x, y, yaw = pose
    d = robot.footprint_offset_x_m - robot.axle_offset_x_m
    return x + d * math.cos(yaw), y + d * math.sin(yaw)
