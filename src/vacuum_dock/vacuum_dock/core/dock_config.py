"""Parameters of the stock `opennav_docking` server generated from the robot profile (spec 012, D-37, D-40).

Pure Python, no ROS. The launch merges the dict with `config/opennav_docking.yaml`; no number is copied by hand
(012-R25). `scale_timeouts` stretches the wall-clock bounds for a slow simulator (012-R24).
"""
import math
from typing import Any, Dict, Iterable

from vacuum_sim_bridge.dock_profile import DockProfile

DOCK_NAME = 'home_dock'
PLUGIN_NAME = 'simple_charging_dock'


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


def scale_timeouts(params: Dict[str, Any], names: Iterable[str], sim_slowdown: float) -> Dict[str, Any]:
    """Copy of `params` with the listed timeout parameters multiplied by `sim_slowdown` (>= 1.0, finite)."""
    if not (math.isfinite(sim_slowdown) and sim_slowdown >= 1.0):
        raise ValueError(f'sim_slowdown must be a finite number >= 1.0, got {sim_slowdown!r}')
    out = dict(params)
    for name in names:
        if name in out:
            out[name] = out[name] * sim_slowdown
    return out
