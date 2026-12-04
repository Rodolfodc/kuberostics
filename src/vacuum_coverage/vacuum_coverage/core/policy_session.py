"""PolicyEscapeSession: one Escape goal where a learned policy replaces the primary phase (spec 008-R14, R17).
No ROS imports (D-18).

Toolbox class (D-19): it owns no clock, reads no topic and publishes nothing. It is an `EscapeSession` whose
primary phase is `policy.act(observation)` instead of the reverse-and-turn attempts of 005-R08 to R10. The goal
timeout, the odometry rules and the fallback sweep (005-R11) are those of the base class and `EscapeScript`.

Per step, in this order (the session timeout and the missing-odometry failure come first, in the base class):

1. front clearance >= `front_clearance_m` AND the robot has made progress since the policy phase began (at least one
   policy step and a displacement of `policy_min_move_m` or a heading change of `policy_min_turn_rad`, 008-R24):
   success (phase `primary`). A clear laser front alone is not progress: an obstacle below the laser plane leaves
   the front clear while the robot is stuck;
2. `primary_budget_s` used up: WARN, hand over to the fallback sweep;
3. otherwise build the observation, run the policy, publish the action of the table (limited to the configured
   speeds). A missing scan, an error in the observation builder or in the policy, or a non-finite logit abandons
   the policy phase at once (008-R17): the fallback starts on the same step. A start pose the builder refuses (not
   finite) abandons it on the first step, before anything else.

`strategy` is what really ran: `rl` once the policy phase produced a command (or the success above), `scripted`
when the policy failed before its first command. `last_phase` (008-R18) is where the goal ended: `fallback` once
the policy phase was abandoned, else `policy` when the policy ran, else `scripted`.
"""
import math
from typing import Callable, List, Optional, Sequence, Union

from vacuum_coverage.core.escape_policy import ACTIONS, ObservationBuilder, command_for_action
from vacuum_coverage.core.escape_script import Command, EscapeConfig, Pose, Result
from vacuum_coverage.core.escape_session import EscapeSession, OutcomeStub, _noop


def policy_config_problems(config: EscapeConfig, check_period_s: float) -> List[str]:
    """Why `strategy: policy` cannot run with this configuration (empty list when it can): the action table must
    fit the speed limits and the weights check period must be positive. `config` has passed `validate()`."""
    top_v = max(abs(v) for v, _ in ACTIONS)
    top_w = max(abs(w) for _, w in ACTIONS)
    problems = []
    if top_v > config.max_linear_speed_m_s or top_w > config.max_angular_speed_rad_s:
        problems.append(f'policy action table ({top_v} m/s, {top_w} rad/s) exceeds the limits '
                        f'({config.max_linear_speed_m_s} m/s, {config.max_angular_speed_rad_s} rad/s)')
    if check_period_s <= 0.0:
        problems.append('policy_check_period_s must be > 0')
    return problems


class PolicyEscapeSession(EscapeSession):
    def __init__(self, config: EscapeConfig, policy, stub: Optional[OutcomeStub] = None,
                 logger: Callable[[str, str], None] = _noop, metrics: Callable[[str, float], None] = _noop):
        """`policy` is any object with `act(obs) -> int` and the attributes `range_cap_m` and `n_sectors`
        (a loaded `PolicyInference`)."""
        super().__init__(config, 'auto', stub, logger, metrics)
        self._policy = policy
        self._builder = ObservationBuilder(config.primary_budget_s, n_sectors=policy.n_sectors,
                                           range_cap_m=policy.range_cap_m)
        self.strategy = 'scripted'
        self.fell_back = False            # the fallback sweep took over from the policy phase
        self.policy_steps = 0
        self._mode = 'idle'               # idle | policy | fallback | done
        self._reset_error: Optional[str] = None
        self._tp: Optional[float] = None
        self._prev: Optional[int] = None
        self._origin: Optional[Pose] = None
        self._last_yaw = 0.0
        self._turned = 0.0                # accumulated |heading change| since the policy phase began

    def start(self, t: float, event_ranges: Sequence[float], pose: Optional[Pose], angle_min: float,
              angle_increment: float, timeout_s: float = 0.0) -> None:
        super().start(t, event_ranges, pose, angle_min, angle_increment, timeout_s)
        self.strategy = 'scripted'
        self.fell_back = False
        self.policy_steps = 0
        self._tp, self._prev = None, None
        self._origin, self._turned = pose, 0.0
        self._last_yaw = pose[2] if pose is not None else 0.0
        self._mode = 'idle'
        self._reset_error = None
        if pose is not None:
            self._mode = 'policy'
            self._reset_error = self._reset_builder(pose)

    @property
    def last_phase(self) -> str:
        if self.fell_back:
            return 'fallback'
        return 'policy' if self.strategy == 'rl' else 'scripted'

    def snapshot(self) -> dict:
        snap = super().snapshot()
        snap.update({'strategy': self.strategy, 'policy_mode': self._mode, 'fell_back': self.fell_back})
        return snap

    # ----------------------------------------------------------------- private

    def _reset_builder(self, pose: Pose) -> Optional[str]:
        """Gives the observation builder its start pose; returns why it refused, if it did (008-R17)."""
        try:
            self._builder.reset(pose)
        except Exception as exc:  # noqa: BLE001 - any failure of the learned part means: use the fallback (008-R17)
            return 'observation reset failed: %s: %s' % (type(exc).__name__, exc)
        self._log('INFO', 'policy phase start: budget %.1f s' % self.config.primary_budget_s)
        return None

    def _auto_step(self, t: float, pose: Pose, front_range: Optional[float], rear_range: Optional[float],
                   ranges: Optional[Sequence[float]]) -> Union[Command, Result]:
        if self._mode != 'policy':
            return self._script.step(t, pose, front_range, rear_range)
        if self._reset_error is not None:
            self._abandon(t, pose, self._reset_error)
            return self._script.step(t, pose, front_range, rear_range)
        cfg = self.config
        if self._tp is None:
            self._tp = t
        self._track(pose)
        if front_range is not None and front_range >= cfg.front_clearance_m and self._progressed(pose):
            self.strategy = 'rl'
            self._log('INFO', 'policy phase done: front clear (%.2f m) after %d steps' % (front_range,
                                                                                         self.policy_steps))
            self._mode = 'done'
            return Result(True, 'front clear (%.2f m) after the policy phase' % front_range, 'primary')
        if t - self._tp >= cfg.primary_budget_s:
            self._abandon(t, pose, 'primary budget %.1f s used up' % cfg.primary_budget_s)
            return self._script.step(t, pose, front_range, rear_range)
        try:
            if ranges is None:
                raise ValueError('no scan')
            obs = self._builder.build(ranges, pose, t - self._tp, self._prev)
            action = self._policy.act(obs)
            v, w = command_for_action(action)
        except Exception as exc:  # noqa: BLE001 - any failure of the learned part means: use the fallback (008-R17)
            self._abandon(t, pose, 'policy failed: %s: %s' % (type(exc).__name__, exc))
            return self._script.step(t, pose, front_range, rear_range)
        self._prev = action
        self.strategy = 'rl'
        self.policy_steps += 1
        v = max(-cfg.max_linear_speed_m_s, min(cfg.max_linear_speed_m_s, v))
        w = max(-cfg.max_angular_speed_rad_s, min(cfg.max_angular_speed_rad_s, w))
        return Command(v, w)

    def _track(self, pose: Pose) -> None:
        self._turned += abs(math.atan2(math.sin(pose[2] - self._last_yaw), math.cos(pose[2] - self._last_yaw)))
        self._last_yaw = pose[2]

    def _progressed(self, pose: Pose) -> bool:
        """At least one policy step and a real displacement or heading change (008-R24)."""
        if self.policy_steps < 1 or self._origin is None:
            return False
        moved = math.hypot(pose[0] - self._origin[0], pose[1] - self._origin[1])
        return moved >= self.config.policy_min_move_m or self._turned >= self.config.policy_min_turn_rad

    def _abandon(self, t: float, pose: Pose, reason: str) -> None:
        self._log('WARN', 'policy phase abandoned after %d steps (%s): running the fallback sweep'
                  % (self.policy_steps, reason))
        self.fell_back = True
        self._mode = 'fallback'
        self._script.begin_fallback(t, pose)
