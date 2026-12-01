"""Trap (`vacuum-trap/1`, specs 009b and 009c) to a start of `EscapeEnv2D` (009b-R12).

A trap is a list of discs and segments in the robot frame: `base_link` at the origin facing +x. Placement is along the
x axis only and deterministic:
- a footprint that overlaps an obstacle at the origin would freeze the robot (every move is refused), so the robot is
  backed off along -x, at most `MAX_BACKOFF_M`, to the first free position;
- otherwise it is pushed along +x into contact (clearance below `STEP_M`), as the 008-R05 starts are; with nothing to
  touch within `MAX_PUSH_M` it stays at the origin.
A trap that cannot be placed, or whose start is already an escape (front clear), is not used and is counted.
`class_hint` is free input: anything but the values of the schema becomes `unknown`.

Toolbox (D-19): documents and a `RobotDef` in, starts and counts out. The caller chooses which traps (train or
held-out, `envs.split`) and what share of the episodes they take.
"""
import re
from dataclasses import dataclass
from typing import Iterable, List, Optional, Tuple

import numpy as np

from escape_rl.geometry import Obstacles
from escape_rl.kinematics import axle_to_base, footprint_centre
from escape_rl.laser2d import Laser2D
from escape_rl.robot import RobotDef
from escape_rl.scenarios import Scenario
from vacuum_coverage.core.scan_utils import sector_min

TRAP_SCHEMA = 'vacuum-trap/1'
TRAP_CLASS = 'trap'                    # class name of a trap episode in `info` and the logs
STEP_M = 0.005
MAX_BACKOFF_M = 0.10
MAX_PUSH_M = 0.50
LIMIT_M = 3.0                          # coordinate bound of the schema
MAX_OBSTACLES = 200
CLASS_HINTS = ('corner', 'leg', 'gap', 'wall', 'unknown')
_TRAP_ID = re.compile(r'[a-z0-9_-]{8,64}')
_PICK_STREAM = 15485863                # its own random stream: the synthetic scenarios do not move when traps are off


class TrapError(ValueError):
    """A document that is not a usable `vacuum-trap/1` trap."""


@dataclass(frozen=True)
class Trap:
    trap_id: str
    class_hint: str
    scenario: Scenario


def _number(item: dict, key: str, low: float = -LIMIT_M, high: float = LIMIT_M) -> float:
    v = item.get(key)
    # the range test alone refuses NaN and infinity, and compares huge integers without converting them to float
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not low <= v <= high:
        raise TrapError('%s is not a number in [%g, %g]' % (key, low, high))
    return float(v)


def _obstacle(item) -> Tuple[str, tuple]:
    kind = item.get('type') if isinstance(item, dict) else None
    if kind == 'disc':
        return kind, (_number(item, 'x'), _number(item, 'y'), _number(item, 'r', 0.01, 0.5))
    if kind == 'segment':
        return kind, tuple(_number(item, k) for k in ('x1', 'y1', 'x2', 'y2'))
    raise TrapError('unknown obstacle type %r' % (kind,))


def normalise_class_hint(value) -> str:
    return value if isinstance(value, str) and value in CLASS_HINTS else 'unknown'


def parse_obstacles(doc: dict) -> Obstacles:
    """Checks the fields this adapter reads (the producers validate the full schema) and returns the geometry."""
    if not isinstance(doc, dict) or doc.get('schema') != TRAP_SCHEMA:
        raise TrapError('schema is not %s' % TRAP_SCHEMA)
    if not isinstance(doc.get('trap_id'), str) or not _TRAP_ID.fullmatch(doc['trap_id']):
        raise TrapError('bad trap_id %r' % (doc.get('trap_id'),))
    items = doc.get('obstacles')
    if not isinstance(items, list) or not 1 <= len(items) <= MAX_OBSTACLES:
        raise TrapError('obstacles must hold 1 to %d items' % MAX_OBSTACLES)
    parsed = [_obstacle(i) for i in items]
    return Obstacles.from_lists([v for k, v in parsed if k == 'segment'], [v for k, v in parsed if k == 'disc'])


def _clearance_at(obstacles: Obstacles, robot: RobotDef, dx: float) -> float:
    cx, cy = footprint_centre((robot.axle_offset_x_m + dx, 0.0, 0.0), robot)
    return obstacles.clearance(cx, cy, robot.footprint_radius_m)


def place(obstacles: Obstacles, robot: RobotDef) -> Optional[Tuple[float, float, float]]:
    """Axle-centre start pose of the robot in the trap, or None when the footprint cannot be freed."""
    backoffs = int(round(MAX_BACKOFF_M / STEP_M))
    pushes = int(round(MAX_PUSH_M / STEP_M))
    if _clearance_at(obstacles, robot, 0.0) < 0.0:
        dx = next((-i * STEP_M for i in range(1, backoffs + 1) if _clearance_at(obstacles, robot, -i * STEP_M) >= 0.0), None)
    else:
        touch = next((i for i in range(pushes) if _clearance_at(obstacles, robot, (i + 1) * STEP_M) < 0.0), None)
        dx = 0.0 if touch is None else touch * STEP_M
    return None if dx is None else (robot.axle_offset_x_m + dx, 0.0, 0.0)


def front_is_clear(obstacles: Obstacles, pose, robot: RobotDef) -> bool:
    """The success test of the node (008-R07) on the noise-free scan of the start."""
    ranges = Laser2D(robot).true_ranges(obstacles, axle_to_base(pose, robot.axle_offset_x_m)).tolist()
    front = sector_min(ranges, robot.angle_min_rad, robot.angle_increment_rad, 0.0, robot.front_sector_half_width_rad)
    return front is not None and front >= robot.front_clearance_m


def build_trap(doc: dict, robot: RobotDef) -> Tuple[Optional[Trap], str]:
    """`(trap, 'usable')` or `(None, reason)` with reason in invalid, overlap, trivial."""
    try:
        obstacles = parse_obstacles(doc)
    except TrapError:
        return None, 'invalid'
    pose = place(obstacles, robot)
    if pose is None:
        return None, 'overlap'
    if front_is_clear(obstacles, pose, robot):
        return None, 'trivial'
    scenario = Scenario(TRAP_CLASS, obstacles, pose)
    return Trap(doc['trap_id'], normalise_class_hint(doc.get('class_hint')), scenario), 'usable'


def _build_all(docs: Iterable[dict], robot: RobotDef) -> Tuple[List[tuple], dict]:
    """`(document, trap or None)` for every document, and the count of each outcome of `build_trap`."""
    counts = {'usable': 0, 'invalid': 0, 'overlap': 0, 'trivial': 0}
    built = []
    for doc in docs:
        trap, outcome = build_trap(doc, robot)
        counts[outcome] += 1
        built.append((doc, trap))
    return built, counts


def build_traps(docs: Iterable[dict], robot: RobotDef) -> Tuple[List[Trap], dict]:
    built, counts = _build_all(docs, robot)
    return [trap for _, trap in built if trap is not None], counts


def usable_docs(docs: Iterable[dict], robot: RobotDef) -> Tuple[List[dict], dict]:
    """The documents that make a trap, with `class_hint` normalised, and the counts."""
    built, counts = _build_all(docs, robot)
    return [{**doc, 'class_hint': trap.class_hint} for doc, trap in built if trap is not None], counts


class TrapPool:
    """The usable traps of a run. `draw` is a function of the episode seed alone."""

    def __init__(self, docs: Iterable[dict], robot: RobotDef):
        self.traps, self.counts = build_traps(docs, robot)

    def __len__(self) -> int:
        return len(self.traps)

    def draw(self, episode_seed: int, fraction: float) -> Optional[Scenario]:
        """The trap scenario of this episode, or None when it uses a synthetic one (`fraction` is the trap share)."""
        if not self.traps:
            return None
        rng = np.random.default_rng([episode_seed, _PICK_STREAM])
        if rng.random() >= fraction:
            return None
        return self.traps[int(rng.integers(len(self.traps)))].scenario
