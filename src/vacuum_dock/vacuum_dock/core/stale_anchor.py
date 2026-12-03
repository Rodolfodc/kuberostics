"""Warns when the robot is far from the odometry origin, where the dock pose in odom may be stale (spec 012-R27).

Pure Python, no ROS. The dock is anchored in the odometry frame, which starts at the docked pose; odometry drifts with
the distance travelled, so after a long run the anchor is less exact. Toolbox: it decides, the caller logs state.
"""
import math
from typing import Callable, Optional, Tuple


class StaleAnchorWatch:
    def __init__(self, warn_m: float, logger: Optional[Callable[[str], None]] = None):
        self._warn_m = float(warn_m)
        self._log = logger if logger is not None else (lambda msg: None)
        self._far = False

    def update(self, robot_xy: Optional[Tuple[float, float]]) -> bool:
        """True while the robot is farther than the threshold; logs on each crossing only."""
        if robot_xy is None or self._warn_m <= 0.0:
            return self._far
        distance = math.hypot(robot_xy[0], robot_xy[1])
        far = distance > self._warn_m
        if far and not self._far:
            self._log(f'STALE_ANCHOR: robot {distance:.1f} m from the odom origin (limit {self._warn_m:.1f} m): '
                      'the dock pose in odom may be stale after long runs (odometry drift)')
        elif self._far and not far:
            self._log(f'STALE_ANCHOR cleared: robot back within {self._warn_m:.1f} m of the odom origin')
        self._far = far
        return far
