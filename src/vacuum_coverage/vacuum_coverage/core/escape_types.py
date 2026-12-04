"""Value types of the scripted escape: pose, command, result and configuration (spec 005, 005-R08 to R12).
No ROS imports (D-18). Re-exported by `escape_script`."""
import dataclasses
import math
from dataclasses import dataclass
from typing import List, NamedTuple, Tuple

Pose = Tuple[float, float, float]


class Command(NamedTuple):
    linear: float       # m/s
    angular: float      # rad/s


class Result(NamedTuple):
    success: bool
    reason: str
    phase: str          # 'primary' or 'fallback'


@dataclass(frozen=True)
class EscapeConfig:
    """Parameters of the script. Defaults are those of spec 005 (005-R08 to R12)."""
    reverse_m: float = 0.20
    rear_clearance_m: float = 0.15
    turn_deg_base: float = 90.0
    turn_deg_step: float = 45.0
    front_clearance_m: float = 0.40
    max_attempts: int = 3
    fallback_forward_m: float = 0.30
    reverse_speed_m_s: float = 0.15
    turn_speed_rad_s: float = 1.0
    primary_budget_s: float = 5.0
    fallback_budget_s: float = 11.5
    default_timeout_s: float = 17.0
    front_stop_m: float = 0.15            # the fallback advance stops (and fails) below this front range
    angle_tolerance_rad: float = 0.05     # a turn ends when it is within this of the target (about one control tick)
    distance_tolerance_m: float = 0.01
    range_cap_m: float = 5.0              # readings above this are capped when comparing the sides of the scan
    # Freshness of the sensors, wall clock like the budgets (scaled by sim_slowdown): the bridges publish at the pace
    # of the simulator, so a fixed limit reads a slow but healthy odometry as lost (E4).
    odom_max_age_s: float = 1.0           # older odometry is "lost": the escape fails instead of driving blind
    odom_grace_s: float = 1.0             # a goal waits this long for the first odometry before failing
    scan_max_age_s: float = 1.0           # an older laser gives no clearance (None = not clear)
    # Pocket exit (012-R80, R81): after an undock the robot leaves the dock pocket with the fallback (sweep, face the
    # largest clearance, advance) but with its own advance distance and budget (wall clock, scaled by sim_slowdown).
    pocket_exit_m: float = 0.8
    pocket_exit_budget_s: float = 20.0
    # Learned policy (008-R24): a clear laser front ends the policy phase only after this much real motion, because an
    # obstacle below the laser plane leaves the front clear while the robot is stuck. Odometry units, not scaled.
    policy_min_move_m: float = 0.05
    policy_min_turn_rad: float = 0.3
    # Wheel-bridge limits: PLACEHOLDERS until the wheel-bridge measurement in the simulator. The linear one is
    # the 0.30 m/s limit of spec 009a; the angular one equals the default turn speed. Replace with the measured values.
    max_linear_speed_m_s: float = 0.30
    max_angular_speed_rad_s: float = 1.0

    def fallback_worst_case_s(self) -> float:
        """Sweep 360 degrees + facing turn of 180 degrees + advance, at the configured speeds."""
        w, v = self.turn_speed_rad_s, self.reverse_speed_m_s
        return 2.0 * math.pi / w + math.pi / w + self.fallback_forward_m / v

    def pocket_exit_worst_case_s(self) -> float:
        """Sweep 360 degrees + facing turn of 180 degrees + advance of `pocket_exit_m`, at the configured speeds."""
        w, v = self.turn_speed_rad_s, self.reverse_speed_m_s
        return 3.0 * math.pi / w + self.pocket_exit_m / v

    def for_pocket_exit(self) -> 'EscapeConfig':
        """The configuration of a POCKET_EXIT goal: the fallback with the exit distance and budget (012-R81)."""
        return dataclasses.replace(self, fallback_forward_m=self.pocket_exit_m,
                                   fallback_budget_s=self.pocket_exit_budget_s,
                                   default_timeout_s=self.primary_budget_s + self.pocket_exit_budget_s + 1.0)

    def validate(self) -> List[str]:
        """Problems that make the configuration unusable (empty list when it is valid; 005-R11 c).

        The consistency phase only runs once the basic phase found nothing, because it divides by
        values the basic phase validates.
        """
        return self._basic_problems() or self._consistency_problems()

    def _basic_problems(self) -> List[str]:
        """Phase 1: every field is individually in range (positive, or the stated minimum).

        It guards phase 2: speeds and budgets must be > 0 before any ratio is computed.
        """
        bad = []
        for name in ('reverse_m', 'rear_clearance_m', 'front_clearance_m', 'fallback_forward_m',
                     'reverse_speed_m_s', 'turn_speed_rad_s', 'primary_budget_s', 'fallback_budget_s',
                     'default_timeout_s', 'turn_deg_base', 'range_cap_m', 'pocket_exit_m', 'pocket_exit_budget_s', 'odom_max_age_s', 'odom_grace_s',
                     'scan_max_age_s'):
            if not getattr(self, name) > 0.0:
                bad.append(f'{name} must be > 0')
        for name in ('policy_min_move_m', 'policy_min_turn_rad'):
            if getattr(self, name) < 0.0:
                bad.append(f'{name} must be >= 0')
        if self.max_attempts < 1:
            bad.append('max_attempts must be >= 1')
        if self.turn_deg_step < 0.0:
            bad.append('turn_deg_step must be >= 0')
        return bad

    def _consistency_problems(self) -> List[str]:
        """Phase 2: the fields are consistent with each other and with the wheel-bridge limits.

        It depends on phase 1: fallback_worst_case_s divides by turn_speed_rad_s and
        reverse_speed_m_s, so calling it with a zero speed would raise ZeroDivisionError.
        """
        bad = []
        if self.reverse_speed_m_s > self.max_linear_speed_m_s:
            bad.append(f'reverse_speed_m_s {self.reverse_speed_m_s} exceeds the wheel-bridge limit '
                       f'{self.max_linear_speed_m_s} m/s')
        if self.turn_speed_rad_s > self.max_angular_speed_rad_s:
            bad.append(f'turn_speed_rad_s {self.turn_speed_rad_s} exceeds the wheel-bridge limit '
                       f'{self.max_angular_speed_rad_s} rad/s')
        worst = self.fallback_worst_case_s()
        if worst > self.fallback_budget_s:
            bad.append(f'the fallback worst case ({worst:.2f} s) does not fit fallback_budget_s '
                       f'({self.fallback_budget_s} s)')
        if self.pocket_exit_worst_case_s() > self.pocket_exit_budget_s:
            bad.append(f'the pocket exit worst case ({self.pocket_exit_worst_case_s():.2f} s) does not fit '
                       f'pocket_exit_budget_s ({self.pocket_exit_budget_s} s)')
        if self.primary_budget_s + self.fallback_budget_s >= self.default_timeout_s:
            bad.append(f'primary_budget_s + fallback_budget_s ({self.primary_budget_s + self.fallback_budget_s} s) '
                       f'must be below default_timeout_s ({self.default_timeout_s} s)')
        return bad
