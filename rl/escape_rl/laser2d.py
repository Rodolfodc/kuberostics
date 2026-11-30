"""Simulated laser (008-R03): rays from `base_link` against the 2D obstacles, then noise, dropout and delay.

Toolbox (D-19): holds the beam geometry and the per-episode imperfections, draws randomness only from the generator
the caller passes in (so the episode seed fixes every reading). The output is a plain list of floats like the
`ranges` of a `LaserScan`: a miss, a range beyond `range_max_m` and a range below `range_min_m` are `inf`.
"""
import math
from collections import deque
from typing import List

import numpy as np

from escape_rl.geometry import Obstacles
from escape_rl.robot import RobotDef


class Laser2D:
    def __init__(self, robot: RobotDef, sigma_m: float = 0.0, p_drop: float = 0.0, delay_steps: int = 0):
        self.robot, self.sigma_m, self.p_drop, self.delay_steps = robot, sigma_m, p_drop, int(delay_steps)
        self._angles = robot.beam_angles()
        self._queue: deque = deque()

    def reset(self) -> None:
        self._queue.clear()

    def true_ranges(self, obstacles: Obstacles, base_pose) -> np.ndarray:
        """Noise-free ranges for a `base_link` pose `(x, y, yaw)`."""
        x, y, yaw = base_pose
        r = obstacles.raycast(x, y, self._angles + yaw, self.robot.range_max_m)
        r[r < self.robot.range_min_m] = math.inf
        return r

    def measure(self, obstacles: Obstacles, base_pose, rng: np.random.Generator) -> List[float]:
        """Ranges the node would read: noise on finite hits, dropped beams as `inf`, and the configured delay."""
        r = self.true_ranges(obstacles, base_pose)
        hit = np.isfinite(r)
        if self.sigma_m > 0.0:
            r = np.where(hit, np.maximum(r + rng.normal(0.0, self.sigma_m, r.shape), self.robot.range_min_m), r)
        if self.p_drop > 0.0:
            r = np.where(rng.random(r.shape) < self.p_drop, math.inf, r)
        out = r.tolist()
        if self.delay_steps <= 0:
            return out
        if not self._queue:
            self._queue.extend([out] * self.delay_steps)         # the first scans repeat the first reading
        self._queue.append(out)
        return self._queue.popleft()
