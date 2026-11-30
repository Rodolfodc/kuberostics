"""EscapeScript: the deterministic scripted escape (spec 005, 005-R08 to R11). No ROS imports (D-18).

Toolbox class (D-19): it only computes the next velocity (or the final outcome) from the pose and the clearances
that the caller passes in. It owns no clock (the caller passes `t`), reads no topic, publishes nothing and does not
enforce the goal timeout (005-R12 is the caller's job). Poses are `(x, y, yaw)`; distances and angles come from
the odometry, so a robot that does not move is bounded by the budgets, never by the script.

State machine (every transition is logged, D-20)::

    REVERSE -> TURN -> (front clear? DONE success : next attempt: REVERSE ...)
    primary ends at max_attempts or primary_budget_s, whichever is first (an attempt in progress is abandoned)
    FALLBACK_SWEEP (360 deg, record front clearance per heading) -> FALLBACK_FACE (largest clearance, 0..180 deg)
        -> front clear? FALLBACK_ADVANCE : DONE failure -> DONE (success unless the advance met an obstacle)
    fallback_budget_s expired -> DONE failure

Left/right of the turn is decided once, at `start`, from the scan of the stuck event (mean range per side, tie to
the left); the same direction is used by every attempt and by the sweep.

Front clearance: `front_range` is the minimum range in the front sector, computed by the caller (see
`scan_utils.sector_min`). `None` means "no valid reading" and is NOT a clear front. `rear_range=None` means the
scan does not cover the rear: the rear check is skipped.
"""
from typing import Callable, Optional, Sequence, Union

from vacuum_coverage.core.escape_states import STATES, ScriptData, State, StepContext, Transition
from vacuum_coverage.core.escape_types import Command, EscapeConfig, Pose, Result  # noqa: F401 (public API)
from vacuum_coverage.core.scan_utils import side_means, wrap_angle

# The longest legal chain is 3 (REVERSE -> TURN -> REVERSE -> TURN); the limit only guards against bugs.
MAX_TRANSITIONS_PER_STEP = 8


def _noop(*_args) -> None:
    return None


class EscapeScript:
    def __init__(self, config: Optional[EscapeConfig] = None,
                 logger: Callable[[str, str], None] = _noop, metrics: Callable[[str, float], None] = _noop):
        self.config = config or EscapeConfig()
        problems = self.config.validate()
        if problems:
            raise ValueError('; '.join(problems))
        self._log = logger
        self._metrics = metrics
        self.state = 'IDLE'
        self._result: Optional[Result] = None
        self._data = ScriptData()
        self._last_pose: Pose = (0.0, 0.0, 0.0)

    # ------------------------------------------------------------------ public

    def start(self, event_ranges: Sequence[float], pose: Pose, angle_min: float, angle_increment: float) -> None:
        """Begins a new escape. `event_ranges` is `StuckEvent.scan_ranges` and `angle_min`/`angle_increment` its
        geometry (the event does not carry them, the caller takes them from the live laser)."""
        left, right = side_means(event_ranges, angle_min, angle_increment, self.config.range_cap_m)
        self._data = ScriptData(direction=1.0 if left >= right else -1.0)      # ties go left (005-R09)
        self._result = None
        self._last_pose = pose
        self._log('INFO', f'escape start: left mean {left:.2f} m, right mean {right:.2f} m -> turn '
                          f'{"left" if self._data.direction > 0 else "right"}')
        self._enter('REVERSE', 0.0, pose, None, None)

    def step(self, t: float, pose: Pose, front_range: Optional[float],
             rear_range: Optional[float]) -> Union[Command, Result]:
        if self.state == 'IDLE':
            raise RuntimeError('step() before start()')
        if self._result is not None:
            return self._result
        cfg, data = self.config, self._data
        if data.t0 is None:
            data.t0 = t
        data.yaw_acc += wrap_angle(pose[2] - self._last_pose[2])
        self._last_pose = pose
        if STATES[self.state].primary and t - data.t0 >= cfg.primary_budget_s:
            self._log('WARN', f'primary budget {cfg.primary_budget_s:.1f} s used up in {self.state} of attempt '
                              f'{data.attempt + 1}: attempt abandoned, running the fallback')
            self._enter('FALLBACK_SWEEP', t, pose, front_range, rear_range)
        if self.state.startswith('FALLBACK') and t - data.t_fallback >= cfg.fallback_budget_s:
            return self._finish(Result(False, 'fallback budget exhausted', 'fallback'))
        return self._run_states(t, pose, front_range, rear_range)

    def begin_fallback(self, t: float, pose: Pose) -> None:
        """Abandons the primary phase and starts the fallback sweep at `t` (spec 008-R14, R17: the learned policy
        replaces the primary phase, this method hands over to the deterministic fallback). Call it after `start`,
        so the turn direction is the one decided from the event scan. The fallback budget counts from `t`."""
        if self.state == 'IDLE':
            raise RuntimeError('begin_fallback() before start()')
        if self._result is not None or not STATES[self.state].primary:
            return
        self._last_pose = pose
        self._enter('FALLBACK_SWEEP', t, pose, None, None)

    def snapshot(self) -> dict:
        res = self._result
        return {'state': self.state, 'attempt': self._data.attempt,
                'success': None if res is None else res.success,
                'reason': '' if res is None else res.reason}

    # ----------------------------------------------------------------- private

    def _run_states(self, t: float, pose: Pose, front_range: Optional[float],
                    rear_range: Optional[float]) -> Union[Command, Result]:
        """Evaluates the current state; a transition re-evaluates the new state in the same call, until a state
        returns a command or a result."""
        ctx = self._context(t, pose, front_range, rear_range)
        out = STATES[self.state].evaluate(ctx)
        transitions = 0
        settled = not isinstance(out, Transition)
        while not settled:
            transitions += 1
            if transitions > MAX_TRANSITIONS_PER_STEP:
                raise RuntimeError(f'more than {MAX_TRANSITIONS_PER_STEP} state transitions in one step '
                                   f'(last: {self.state} -> {out.state})')
            self._enter(out.state, t, pose, front_range, rear_range)
            out = STATES[self.state].evaluate(ctx)
            settled = not isinstance(out, Transition)
        return self._finish(out) if isinstance(out, Result) else out

    def _context(self, t: float, pose: Pose, front_range: Optional[float],
                 rear_range: Optional[float]) -> StepContext:
        return StepContext(t, pose, front_range, rear_range, self.config, self._data, self._log)

    def _enter(self, name: str, t: float, pose: Pose, front_range: Optional[float],
               rear_range: Optional[float]) -> None:
        new: State = STATES[name]
        self._log('INFO', f'{self.state} -> {name}' + (f' (attempt {self._data.attempt + 1})' if new.primary else ''))
        self.state = name
        self._data.entry_xy = pose[:2]
        self._data.yaw_acc = 0.0
        new.enter(self._context(t, pose, front_range, rear_range))

    def _finish(self, result: Result) -> Result:
        self._result = result
        self._log('INFO' if result.success else 'WARN',
                  f'{self.state} -> DONE: {"success" if result.success else "failure"} ({result.phase}): '
                  f'{result.reason}')
        self.state = 'DONE'
        self._metrics('escape_success', 1 if result.success else 0)
        return result
