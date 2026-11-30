"""States of the scripted escape (State pattern, spec 005-R08 to R11). No ROS imports (D-18).

Toolbox (D-19): a state only computes. `evaluate(ctx)` returns one of

- a `Command` (stay in this state and apply the command),
- a `Result` (the escape is over),
- a `Transition` (move to another state; `EscapeScript` re-evaluates the new state in the same step).

The only thing a state may change is the shared `ScriptData` (counters and samples of the session) and it may call
`ctx.log`. Entering a state (resetting the odometry reference, logging the transition) is the script's job.
"""
import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, NamedTuple, Optional, Tuple, Union

from vacuum_coverage.core.escape_types import Command, EscapeConfig, Pose, Result


class Transition(NamedTuple):
    state: str          # name of the next state


@dataclass
class ScriptData:
    """What the states share during one escape."""
    direction: float = 1.0                                   # +1 left, -1 right, decided at start
    attempt: int = 0
    t0: Optional[float] = None                               # time of the first step
    t_fallback: Optional[float] = None                       # time the fallback began
    samples: List[Tuple[float, float]] = field(default_factory=list)     # (swept angle, front clearance)
    face_angle: float = 0.0
    face_dir: float = 1.0
    entry_xy: Tuple[float, float] = (0.0, 0.0)               # position when the current state was entered
    yaw_acc: float = 0.0                                     # yaw turned since the current state was entered

    def distance(self, pose: Pose) -> float:
        return math.hypot(pose[0] - self.entry_xy[0], pose[1] - self.entry_xy[1])


@dataclass(frozen=True)
class StepContext:
    t: float
    pose: Pose
    front_range: Optional[float]
    rear_range: Optional[float]
    config: EscapeConfig
    data: ScriptData
    log: Callable[[str, str], None]

    @property
    def front_ok(self) -> bool:
        """`None` (no valid reading) is NOT a clear front."""
        return self.front_range is not None and self.front_range >= self.config.front_clearance_m


Outcome = Union[Command, Result, Transition]


class State:
    name = ''
    primary = False             # part of the primary phase (bounded by primary_budget_s)

    def enter(self, ctx: StepContext) -> None:
        """Hook run when the script enters the state (after the odometry reference was reset)."""

    def evaluate(self, ctx: StepContext) -> Outcome:
        raise NotImplementedError


class Reverse(State):
    name = 'REVERSE'
    primary = True

    def evaluate(self, ctx: StepContext) -> Outcome:
        cfg, d = ctx.config, ctx.data
        blocked = ctx.rear_range is not None and ctx.rear_range < cfg.rear_clearance_m
        if d.distance(ctx.pose) >= cfg.reverse_m - cfg.distance_tolerance_m or blocked:
            ctx.log('INFO', f'reverse done ({d.distance(ctx.pose):.2f} m{", rear blocked" if blocked else ""})')
            return Transition('TURN')
        return Command(-cfg.reverse_speed_m_s, 0.0)


class Turn(State):
    name = 'TURN'
    primary = True

    def evaluate(self, ctx: StepContext) -> Outcome:
        cfg, d = ctx.config, ctx.data
        target = math.radians(cfg.turn_deg_base + d.attempt * cfg.turn_deg_step)
        if not d.direction * d.yaw_acc >= target - cfg.angle_tolerance_rad:
            return Command(0.0, d.direction * cfg.turn_speed_rad_s)
        if ctx.front_ok:
            return Result(True, f'front clear ({ctx.front_range:.2f} m) after attempt {d.attempt + 1}', 'primary')
        ctx.log('INFO', f'attempt {d.attempt + 1} failed: front range {ctx.front_range}')
        d.attempt += 1
        if d.attempt >= cfg.max_attempts:
            ctx.log('WARN', f'{cfg.max_attempts} attempts exhausted, running the fallback')
            return Transition('FALLBACK_SWEEP')
        return Transition('REVERSE')


class FallbackSweep(State):
    name = 'FALLBACK_SWEEP'

    def enter(self, ctx: StepContext) -> None:
        ctx.data.t_fallback = ctx.t
        ctx.data.samples = []

    def evaluate(self, ctx: StepContext) -> Outcome:
        cfg, d = ctx.config, ctx.data
        if ctx.front_range is not None:
            d.samples.append((d.direction * d.yaw_acc, min(ctx.front_range, cfg.range_cap_m)))
        if not d.direction * d.yaw_acc >= 2.0 * math.pi - cfg.angle_tolerance_rad:
            return Command(0.0, d.direction * cfg.turn_speed_rad_s)
        plan_facing(d, ctx.log)
        return Transition('FALLBACK_FACE')


class FallbackFace(State):
    name = 'FALLBACK_FACE'

    def evaluate(self, ctx: StepContext) -> Outcome:
        cfg, d = ctx.config, ctx.data
        if not d.face_dir * d.yaw_acc >= d.face_angle - cfg.angle_tolerance_rad:
            return Command(0.0, d.face_dir * cfg.turn_speed_rad_s)
        if not ctx.front_ok:
            return Result(False, f'front blocked after facing (range {ctx.front_range})', 'fallback')
        return Transition('FALLBACK_ADVANCE')


class FallbackAdvance(State):
    name = 'FALLBACK_ADVANCE'

    def evaluate(self, ctx: StepContext) -> Outcome:
        cfg, d = ctx.config, ctx.data
        if ctx.front_range is not None and ctx.front_range < cfg.front_stop_m:
            return Result(False, f'advance blocked by an obstacle (range {ctx.front_range:.2f} m)', 'fallback')
        if d.distance(ctx.pose) >= cfg.fallback_forward_m - cfg.distance_tolerance_m:
            return Result(True, f'advanced {d.distance(ctx.pose):.2f} m toward the free heading', 'fallback')
        return Command(cfg.reverse_speed_m_s, 0.0)


class Done(State):
    """Terminal marker: the script returns its stored result before evaluating any state."""
    name = 'DONE'

    def evaluate(self, ctx: StepContext) -> Outcome:
        raise RuntimeError('the DONE state is terminal and is never evaluated')


STATES: Dict[str, State] = {s.name: s for s in (Reverse(), Turn(), FallbackSweep(), FallbackFace(),
                                                FallbackAdvance(), Done())}


def plan_facing(data: ScriptData, log: Callable[[str, str], None]) -> None:
    """Picks the heading of the largest front clearance seen during the sweep: the middle of the first run of
    samples at the maximum (so the robot faces the centre of an opening, not its edge)."""
    if not data.samples:
        data.face_angle, data.face_dir = 0.0, 1.0
        log('WARN', 'sweep recorded no front clearance: no facing turn')
        return
    best = max(c for _, c in data.samples)
    idx = [i for i, (_, c) in enumerate(data.samples) if c >= best - 1e-9]
    run = [idx[0]]
    for i in idx[1:]:
        if i != run[-1] + 1:
            break
        run.append(i)
    theta = data.samples[run[len(run) // 2]][0]          # swept angle in the sweep direction, 0..2pi
    theta = min(max(theta, 0.0), 2.0 * math.pi)
    if theta <= math.pi:
        data.face_angle, data.face_dir = theta, data.direction
    else:
        data.face_angle, data.face_dir = 2.0 * math.pi - theta, -data.direction
    log('INFO', f'largest clearance {best:.2f} m at {math.degrees(theta):.0f} deg of the sweep: '
                f'facing turn {math.degrees(data.face_angle):.0f} deg '
                f'{"left" if data.face_dir > 0 else "right"}')
