"""Scenario sampler (008-R05): the four stuck classes made of primitives, started in contact.

Toolbox (D-19): `sample_scenario(cls, rng, robot, cfg)` returns obstacles and the axle-centre start pose. All
randomness comes from `rng`, so the episode seed fixes the layout. Layouts are built in a local frame where the
footprint disc is at the origin, then moved by a random rigid transform so no direction is special.

Classes: `corner` (two perpendicular walls, robot facing in), `leg` (1 to 4 furniture legs, robot touching one),
`gap` (a doorway of 0.36 to 0.42 m, robot wedged in it and facing across it), `wall` (one wall, oblique heading).
"""
import math
from dataclasses import dataclass
from typing import Tuple

import numpy as np

from escape_rl.geometry import Obstacles, box_segments
from escape_rl.robot import RobotDef

CLASSES = ('corner', 'leg', 'gap', 'wall')


@dataclass
class Scenario:
    cls: str
    obstacles: Obstacles
    pose: Tuple[float, float, float]      # axle-centre pose (x, y, yaw)
    n_distractors: int = 0


def _u(rng, lo_hi):
    return float(rng.uniform(lo_hi[0], lo_hi[1]))


def _wall(rng, robot, cfg):
    R = robot.footprint_radius_m
    c = _u(rng, cfg['start_clearance_m'])
    segs = [(R + c, -3.0, R + c, 3.0)]
    yaw = float(rng.choice([-1.0, 1.0])) * math.radians(float(rng.uniform(0.0, cfg['wall']['max_heading_deg'])))
    return Obstacles.from_lists(segs, []), yaw


def _corner(rng, robot, cfg):
    R, k = robot.footprint_radius_m, cfg['corner']
    c1, c2 = _u(rng, cfg['start_clearance_m']), _u(rng, cfg['start_clearance_m'])
    # walls along the +x and +y axes from the vertex at the origin; the disc centre is at (a, b)
    b = R + c1
    a = R + c2 if rng.random() < k['touch_both_prob'] else R + _u(rng, k['slack_m'])
    segs = [(0.0, 0.0, 3.0, 0.0), (0.0, 0.0, 0.0, 3.0)]
    toward_vertex = math.atan2(-b, -a)
    yaw = toward_vertex + math.radians(_u(rng, (-k['heading_spread_deg'], k['heading_spread_deg'])))
    obs = Obstacles.from_lists(segs, [])
    return obs.transformed(0.0, -a, -b), yaw       # shift so the disc centre is the origin


def _leg(rng, robot, cfg):
    R, k = robot.footprint_radius_m, cfg['leg']
    n = int(rng.integers(k['n_legs'][0], k['n_legs'][1] + 1))
    yaw = float(rng.uniform(-math.pi, math.pi))
    c = _u(rng, cfg['start_clearance_m'])
    r0 = _u(rng, k['radius_m'])
    ang = yaw + math.radians(_u(rng, (-k['heading_spread_deg'], k['heading_spread_deg'])))
    p0 = np.array([math.cos(ang), math.sin(ang)]) * (R + r0 + c)
    discs = [(p0[0], p0[1], r0)]
    if n > 1:
        s = _u(rng, k['spacing_m'])
        corners = [(s, 0.0), (s, s), (0.0, s)]
        for _ in range(30):                                # try orientations until the other legs clear the robot
            phi = float(rng.uniform(-math.pi, math.pi))
            rr = np.array([[math.cos(phi), -math.sin(phi)], [math.sin(phi), math.cos(phi)]])
            others = []
            for off in corners[:n - 1]:
                p = p0 + rr @ np.array(off)
                r = _u(rng, k['radius_m'])
                others.append((p[0], p[1], r))
            if all(math.hypot(x, y) - r - R >= 0.012 for x, y, r in others):
                discs += others
                break
    return Obstacles.from_lists([], discs), yaw


def _gap(rng, robot, cfg):
    R, k = robot.footprint_radius_m, cfg['gap']
    g = _u(rng, k['width_m'])
    c = min(_u(rng, cfg['start_clearance_m']), g / 2.0 - R)
    y_c = float(rng.choice([-1.0, 1.0])) * (g / 2.0 - R - c)
    x_c = _u(rng, k['along_m'])
    t, ln = k['thickness_m'], k['length_m']
    segs = (box_segments(t / 2.0, g / 2.0 + ln / 2.0, t / 2.0, ln / 2.0)
            + box_segments(t / 2.0, -g / 2.0 - ln / 2.0, t / 2.0, ln / 2.0))
    base = 0.0 if rng.random() < 0.5 else math.pi
    yaw = base + float(rng.choice([-1.0, 1.0])) * math.radians(_u(rng, k['heading_deg']))
    return Obstacles.from_lists(segs, []).transformed(0.0, -x_c, -y_c), yaw


_BUILDERS = {'corner': _corner, 'leg': _leg, 'gap': _gap, 'wall': _wall}


def _distractors(rng, robot, cfg, base: Obstacles) -> Tuple[Obstacles, int]:
    k = cfg['distractors']
    n = int(rng.integers(k['count'][0], k['count'][1] + 1))
    placed = Obstacles()
    count = 0
    for _ in range(n):
        for _try in range(10):
            ang, dist = float(rng.uniform(-math.pi, math.pi)), _u(rng, k['area_m'])
            cx, cy = dist * math.cos(ang), dist * math.sin(ang)
            if rng.random() < 0.5:
                item = Obstacles.from_lists([], [(cx, cy, _u(rng, (0.02, 0.15)))])
            else:
                a, ln = float(rng.uniform(-math.pi, math.pi)), _u(rng, (0.3, 1.0))
                dx, dy = 0.5 * ln * math.cos(a), 0.5 * ln * math.sin(a)
                item = Obstacles.from_lists([(cx - dx, cy - dy, cx + dx, cy + dy)], [])
            if item.clearance(0.0, 0.0, robot.footprint_radius_m) >= k['min_clearance_m']:
                placed = placed.merged(item)
                count += 1
                break
    return placed, count


def sample_scenario(cls: str, rng: np.random.Generator, robot: RobotDef, cfg: dict) -> Scenario:
    """One scenario of class `cls`. `cfg` is the `scenario` section of env_v1.yaml."""
    if cls not in _BUILDERS:
        raise ValueError('unknown class %r' % (cls,))
    obs, yaw = _BUILDERS[cls](rng, robot, cfg)
    extra, n = _distractors(rng, robot, cfg, obs)
    obs = obs.merged(extra)
    # the disc centre is the local origin; the axle centre is `footprint_offset - axle_offset` behind it along the heading
    shift = robot.axle_offset_x_m - robot.footprint_offset_x_m
    local = (shift * math.cos(yaw), shift * math.sin(yaw), yaw)
    theta, tx, ty = float(rng.uniform(-math.pi, math.pi)), float(rng.uniform(-5, 5)), float(rng.uniform(-5, 5))
    c, s = math.cos(theta), math.sin(theta)
    pose = (c * local[0] - s * local[1] + tx, s * local[0] + c * local[1] + ty, local[2] + theta)
    return Scenario(cls, obs.transformed(theta, tx, ty), pose, n)
