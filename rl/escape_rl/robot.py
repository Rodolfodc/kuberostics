"""Robot definition: loads `configs/robot.yaml`, the single source of the robot numbers of the 2D environment.

Toolbox class (D-19): it only reads and validates numbers. The environment, the laser and the kinematics take a
`RobotDef` as an argument, so no robot number is written anywhere else in `escape_rl`.
"""
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Tuple

import yaml

DEFAULT_PATH = Path(__file__).resolve().parents[1] / 'configs' / 'robot.yaml'


@dataclass(frozen=True)
class RobotDef:
    # drive
    wheel_radius_m: float
    wheel_separation_m: float
    axle_offset_x_m: float
    max_linear_m_s: float
    max_angular_rad_s: float
    command_timeout_s: float
    # footprint
    footprint_radius_m: float
    footprint_offset_x_m: float
    # laser
    n_beams: int
    angle_min_rad: float
    angle_increment_rad: float
    range_min_m: float
    range_max_m: float
    laser_xyz_m: Tuple[float, float, float]
    # observation
    n_sectors: int
    range_cap_m: float
    # control
    rate_hz: float
    substep_s: float
    # actions
    action_v_m_s: float
    action_w_rad_s: float
    action_table: Tuple[Tuple[float, float], ...]       # (linear m/s, angular rad/s), already scaled
    # escape
    front_clearance_m: float
    front_sector_half_width_rad: float
    primary_budget_s: float
    fallback_budget_s: float

    @property
    def dt(self) -> float:
        return 1.0 / self.rate_hz

    @property
    def n_substeps(self) -> int:
        return int(round(self.dt / self.substep_s))

    def beam_angles(self):
        import numpy as np
        return self.angle_min_rad + self.angle_increment_rad * np.arange(self.n_beams)


def robot_from_dict(d: dict) -> RobotDef:
    drive, foot, laser = d['drive'], d['footprint'], d['laser']
    obs, ctl, act, esc = d['observation'], d['control'], d['actions'], d['escape']
    if d.get('schema') != 1:
        raise ValueError('robot.yaml schema %r is not supported' % (d.get('schema'),))
    if foot['shape'] != 'disc':
        raise ValueError('only a disc footprint is modelled')
    v, w = float(act['v_m_s']), float(act['w_rad_s'])
    table = tuple((v * float(a['lin']), w * float(a['ang'])) for a in act['table'])
    r = RobotDef(
        wheel_radius_m=float(drive['wheel_radius_m']), wheel_separation_m=float(drive['wheel_separation_m']),
        axle_offset_x_m=float(drive['axle_offset_x_m']), max_linear_m_s=float(drive['max_linear_m_s']),
        max_angular_rad_s=math.radians(float(drive['max_angular_deg_s'])),
        command_timeout_s=float(drive['command_timeout_s']),
        footprint_radius_m=float(foot['radius_m']), footprint_offset_x_m=float(foot['offset_x_m']),
        n_beams=int(laser['n_beams']), angle_min_rad=math.radians(float(laser['angle_min_deg'])),
        angle_increment_rad=math.radians(float(laser['angle_increment_deg'])),
        range_min_m=float(laser['range_min_m']), range_max_m=float(laser['range_max_m']),
        laser_xyz_m=tuple(float(x) for x in laser['mount_xyz_m']),
        n_sectors=int(obs['n_sectors']), range_cap_m=float(obs['range_cap_m']),
        rate_hz=float(ctl['rate_hz']), substep_s=float(ctl['substep_s']),
        action_v_m_s=v, action_w_rad_s=w, action_table=table,
        front_clearance_m=float(esc['front_clearance_m']),
        front_sector_half_width_rad=float(esc['front_sector_half_width_rad']),
        primary_budget_s=float(esc['primary_budget_s']), fallback_budget_s=float(esc['fallback_budget_s']))
    if r.substep_s > 0.01 + 1e-12 or abs(r.n_substeps * r.substep_s - r.dt) > 1e-9:
        raise ValueError('substep_s must be at most 0.01 s and divide 1/rate_hz')
    return r


def load_robot(path=DEFAULT_PATH) -> RobotDef:
    with open(path, 'r') as f:
        return robot_from_dict(yaml.safe_load(f))
