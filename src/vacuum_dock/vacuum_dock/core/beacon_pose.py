"""Course beacon (range and bearing of the beam origin) to the docked base pose in `map` (spec 012, D-40).

Pure Python, no ROS. Toolbox only (D-19): it computes and logs through the injected callback; staleness, the
meaning of 0.0 (no beam) and publishing belong to the caller.
"""
import math
from typing import Callable, Optional, Tuple

from vacuum_sim_bridge.dock_profile import DockProfile

Pose = Tuple[float, float, float]


class BeaconPoseEstimator:
    def __init__(self, dock: DockProfile, logger: Optional[Callable[[str], None]] = None):
        self._dock = dock
        self._log = logger if logger is not None else (lambda msg: None)
        # The fixed vector from the beam origin to the docked base, in map: the dock does not move (012-R31).
        self._base_from_beam = (dock.docked_base_x - dock.x, dock.docked_base_y - dock.y)

    def estimate(self, strength: float, angle: float, robot_pose: Pose) -> Optional[Pose]:
        """Docked base pose in map from one reading, or None (logged) when the reading is outside the ranges.

        `strength` in (0, 1], `angle` in [-pi, pi] (positive = dock on the left of the sensor), `robot_pose`
        the base pose in map. The yaw is the profile `docked_base_yaw` (012-R32), a fact of the scene.
        """
        if not (math.isfinite(strength) and 0.0 < strength <= 1.0):
            self._log(f'reading rejected: strength {strength!r} outside (0, 1]')
            return None
        if not (math.isfinite(angle) and -math.pi <= angle <= math.pi):
            self._log(f'reading rejected: angle {angle!r} outside [-pi, pi]')
            return None
        d = self._dock.beam_range_m * (1.0 - strength)
        x, y, yaw = robot_pose
        sensor_x = x + self._dock.sensor_forward_m * math.cos(yaw)
        sensor_y = y + self._dock.sensor_forward_m * math.sin(yaw)
        beam_x = sensor_x + d * math.cos(yaw + angle)
        beam_y = sensor_y + d * math.sin(yaw + angle)
        return (beam_x + self._base_from_beam[0], beam_y + self._base_from_beam[1], self._dock.docked_base_yaw)
