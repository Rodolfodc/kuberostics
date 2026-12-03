"""What `dock_pose_estimator` publishes at each tick (spec 012-R30, R33, Q-42). Pure Python, no ROS.

A beam younger than `signal_timeout_s` with strength > 0.0 gives the pose from `BeaconPoseEstimator`; otherwise the
profile pose (the prior) when `no_beam_policy` is `prior`, or nothing when it is `silent`. 0.0 is "no beam" (D-41).
The caller supplies the readings with their receive times, and the robot pose from TF.
"""
from typing import Callable, Optional, Tuple

from vacuum_dock.core.beacon_pose import BeaconPoseEstimator, Pose
from vacuum_sim_bridge.dock_profile import DockProfile

POLICIES = ('prior', 'silent')
SIGNAL_TIMEOUT_S = 0.6                        # 012-R30: age above which a beacon reading is no beam
Reading = Optional[Tuple[float, float]]       # (value, receive time)


class DetectionPolicy:
    def __init__(self, estimator: BeaconPoseEstimator, dock: DockProfile, signal_timeout_s: float,
                 no_beam_policy: str, logger: Optional[Callable[[str], None]] = None):
        if no_beam_policy not in POLICIES:
            raise ValueError(f'no_beam_policy must be one of {POLICIES}, got {no_beam_policy!r}')
        self._estimator = estimator
        self._prior = (dock.docked_base_x, dock.docked_base_y, dock.docked_base_yaw)
        self._timeout = float(signal_timeout_s)
        self._policy = no_beam_policy
        self._log = logger if logger is not None else (lambda msg: None)
        self._beam = False
        self._strength = 0.0
        self._angle = 0.0
        self._published = 0

    def decide(self, now: float, strength: Reading, angle: Reading, robot_pose: Optional[Pose]) -> Optional[Pose]:
        beam = self._fresh(now, strength) > 0.0
        self._note(beam, strength, angle)
        pose = self._prior if self._policy == 'prior' else None
        if beam:
            if robot_pose is None:
                self._log('NO_TF: beam seen but the robot pose in the map frame is not available; '
                          f'{"publishing the prior" if pose else "publishing nothing"}')
            else:
                computed = self._estimator.estimate(strength[0], angle[0] if angle else 0.0, robot_pose)
                pose = computed if computed is not None else pose
        if pose is not None:
            self._published += 1
        return pose

    def _fresh(self, now: float, strength: Reading) -> float:
        if strength is None or now - strength[1] > self._timeout:
            return 0.0
        return strength[0]

    def _note(self, beam: bool, strength: Reading, angle: Reading) -> None:
        self._strength = strength[0] if strength else 0.0
        self._angle = angle[0] if angle else 0.0
        if beam and not self._beam:
            self._log(f'beam found: strength {self._strength:.3f}, angle {self._angle:.3f}')
        elif self._beam and not beam:
            self._log('beam lost: no fresh strength above 0.0')
        self._beam = beam

    def state(self) -> dict:
        return {'beam': self._beam, 'strength': self._strength, 'angle': self._angle, 'published': self._published,
                'no_beam_policy': self._policy}
