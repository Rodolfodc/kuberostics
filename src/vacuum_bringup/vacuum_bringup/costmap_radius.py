"""Robot footprint radius for the Nav2 costmaps (pure Python, no ROS imports; 011-R06).

`robot:=<name>` gives the launch a `robot_radius_m`; nav.launch.py writes it into `robot_radius` of the local and the
global costmap of a copy of the params file, the way sim_slowdown writes its overlay. This module only computes.
"""
import copy
import math
from typing import Any, Dict

COSTMAP_NODES = ('local_costmap', 'global_costmap')


def parse_radius(value: Any) -> float:
    """float >= 0 (0.0 = leave the file as it is); ValueError for text, NaN, infinity or a negative number."""
    try:
        radius = float(value)
    except (TypeError, ValueError):
        raise ValueError(f'robot_radius_m must be a number, got {value!r}') from None
    if not math.isfinite(radius) or radius < 0.0:
        raise ValueError(f'robot_radius_m must be finite and >= 0, got {value!r}')
    return radius


def set_robot_radius(params: Dict[str, Any], radius: float) -> Dict[str, Any]:
    """A copy of the parsed nav2_params.yaml with `robot_radius` of both costmaps set to `radius`. Costmaps that
    are absent are skipped (a user params_file may omit them); the input is not modified."""
    radius = parse_radius(radius)
    out = copy.deepcopy(params)
    for name in COSTMAP_NODES:
        holder = out.get(name, {}).get(name, {}) if isinstance(out.get(name), dict) else {}
        values = holder.get('ros__parameters') if isinstance(holder, dict) else None
        if isinstance(values, dict):
            values['robot_radius'] = radius
    return out


def costmaps_with_radius(params: Dict[str, Any]) -> list:
    """Names of the costmaps of `params` that carry a robot_radius (what set_robot_radius would change)."""
    found = []
    for name in COSTMAP_NODES:
        holder = params.get(name, {}).get(name, {}) if isinstance(params.get(name), dict) else {}
        if isinstance(holder, dict) and isinstance(holder.get('ros__parameters'), dict):
            found.append(name)
    return found
