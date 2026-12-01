"""Parameters of the stock `opennav_docking` server generated from the robot profile (spec 012, D-37, D-40).

Pure Python, no ROS. The launch merges the dict with `config/opennav_docking.yaml`; no number is copied by hand
(012-R25). `scale_timeouts` stretches the wall-clock bounds for a slow simulator (012-R24).
"""
import copy
import math
from typing import Any, Dict, Iterable

from vacuum_sim_bridge.dock_profile import DockProfile

DOCK_NAME = 'home_dock'
PLUGIN_NAME = 'beacon_dock'


def opennav_params(dock: DockProfile) -> Dict[str, Any]:
    """`docking_server` parameters that depend on the dock: the database entry and `staging_x_offset`.

    The stock undock target is the staging pose, so the profile must give both distances the same value
    (012-R62); a different value would silently move the undock target.
    """
    if abs(dock.undock_distance_m - dock.staging_distance_m) > 1e-9:
        raise ValueError(f'dock.undock_distance_m ({dock.undock_distance_m}) must equal '
                         f'dock.staging_distance_m ({dock.staging_distance_m}): the stock server undocks to the '
                         f'staging pose')
    return {'docking_server': {'ros__parameters': {
        'docks': [DOCK_NAME],
        DOCK_NAME: dock.database_entry(),
        PLUGIN_NAME: {'staging_x_offset': dock.staging_offset()},
    }}}


def check_slowdown(sim_slowdown: float) -> float:
    if not (math.isfinite(sim_slowdown) and sim_slowdown >= 1.0):
        raise ValueError(f'sim_slowdown must be a finite number >= 1.0, got {sim_slowdown!r}')
    return sim_slowdown


def scale_timeouts(params: Dict[str, Any], names: Iterable[str], sim_slowdown: float) -> Dict[str, Any]:
    """Copy of `params` with the listed timeout parameters multiplied by `sim_slowdown` (>= 1.0, finite). A dotted
    name addresses a nested parameter. A listed name that is absent is an error: it would stay silently unscaled."""
    check_slowdown(sim_slowdown)
    out = copy.deepcopy(params)
    for name in names:
        *path, leaf = name.split('.')
        holder = out
        for key in path:
            holder = holder.get(key) if isinstance(holder, dict) else None
        if not (isinstance(holder, dict) and leaf in holder):
            raise ValueError(f'timeout {name!r} is not in the parameters: write its value there so it can be scaled')
        holder[leaf] = holder[leaf] * sim_slowdown
    return out


def merge(base: Dict[str, Any], extra: Dict[str, Any]) -> Dict[str, Any]:
    """Recursive merge of two parameter dicts (`extra` wins); neither input is changed."""
    out = copy.deepcopy(base)
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


def server_parameters(static: Dict[str, Any], dock: DockProfile, timeout_names: Iterable[str],
                      sim_slowdown: float) -> Dict[str, Any]:
    """The parameters of `docking_server` for one launch: the static file, the profile part, the scaled timeouts
    (012-R24, R25). `static` is the loaded `config/opennav_docking.yaml`."""
    merged = merge(static, opennav_params(dock))
    params = merged['docking_server']['ros__parameters']
    merged['docking_server']['ros__parameters'] = scale_timeouts(params, timeout_names, sim_slowdown)
    return merged
