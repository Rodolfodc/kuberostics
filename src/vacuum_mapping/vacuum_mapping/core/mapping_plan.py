"""Decisions of mapping.launch.py, with no ROS and no launch imports (D-18).

WHY: the mode (SLAM or a saved map), the nodes the lifecycle manager must list, the timeouts for a slow simulator
and the recorded start pose are testable rules; the launch file only turns them into actions.
"""
from __future__ import annotations

import math
import os
from enum import Enum
from typing import Dict, Optional, Tuple

from ..rooms_io import read_rooms
from .types import Logger, null_logger

Pose = Tuple[float, float, float]

DEFAULT_MAP_NAME = 'house'
TRANSFORM_TIMEOUT_FLOOR_S = 1.0     # two periods of the about 2 Hz odometry of the simulated robot
# Scans are spaced in ROBOT time: at 1.5 rad/s (above any teleop or coverage turn) 0.1 s is 0.15 rad, under half of
# coarse_search_angle_offset (0.349). The bridges stamp with wall time, so the wall interval is this times sim_slowdown.
MIN_SCAN_INTERVAL_ROBOT_S = 0.1


class MappingMode(Enum):
    SLAM = 'slam'            # slam_toolbox builds /map and owns map -> odom; nav2 map_saver writes it
    MAP_FILE = 'map_file'    # nav2 map_server loads /map; a static transform owns map -> odom


def mapping_mode(map_file: str) -> MappingMode:
    """003-R06: `map_file` selects the saved-map mode."""
    return MappingMode.MAP_FILE if map_file else MappingMode.SLAM


EXPLORATION_NODE = 'exploration_server'


def managed_nodes(mode: MappingMode, exploration: bool = False) -> Tuple[str, ...]:
    """Lifecycle nodes of a mode, in activation order. Exactly one of them owns /map. `exploration` appends the
    `exploration_server` (003-R10, R35): it needs /map, so it comes after the map owner."""
    match mode:
        case MappingMode.SLAM:
            nodes = ('slam_toolbox', 'map_saver', 'room_segmenter')
        case MappingMode.MAP_FILE:
            nodes = ('map_server', 'room_segmenter')
    return nodes + ((EXPLORATION_NODE,) if exploration else ())


def resolve_map_name(map_name: str, map_file: str) -> str:
    """An explicit name wins; else the stem of `map_file`; else `house`."""
    if map_name:
        return map_name
    if map_file:
        return os.path.splitext(os.path.basename(map_file))[0]
    return DEFAULT_MAP_NAME


def resolve_maps_dir(maps_dir: str, map_file: str) -> str:
    """Absolute directory of the map and rooms files: explicit, else that of `map_file`, else ./maps."""
    if maps_dir:
        return os.path.abspath(os.path.expanduser(maps_dir))
    if map_file:
        return os.path.dirname(os.path.abspath(os.path.expanduser(map_file)))
    return os.path.abspath('maps')


def slam_timing(sim_slowdown: float) -> Dict[str, float]:
    """slam_toolbox time parameters (wall seconds) for a simulator `sim_slowdown` times slower than real time.

    transform_timeout never goes below the floor, so that factor 1.0 does not drop every scan of the simulated robot.
    """
    factor = float(sim_slowdown)
    if not math.isfinite(factor) or factor <= 0.0:
        raise ValueError('sim_slowdown must be a number > 0, got %r' % sim_slowdown)
    return {
        'transform_timeout': max(TRANSFORM_TIMEOUT_FLOOR_S, 0.2 * factor),
        'minimum_time_interval': MIN_SCAN_INTERVAL_ROBOT_S * factor,
        'map_update_interval': 2.0 * factor,
    }


# exploration_server budgets (003-R10, R11): wall seconds inside the node, like the other wall-clock timeouts they are
# multiplied by sim_slowdown. The defaults are those of ExplorationConfig (a test keeps them equal).
EXPLORATION_WALL_CLOCK_PARAMS = {'frontier_timeout_s': 60.0, 'explore_timeout_s': 900.0}


def exploration_timeouts(sim_slowdown: float) -> Dict[str, float]:
    """exploration_server time parameters (wall seconds) for a simulator `sim_slowdown` times slower than real time.

    A frontier trip of Nav2 takes `sim_slowdown` times longer in wall time, so the 60 s per frontier and the 900 s
    for the whole exploration scale with it (at 11, 60 s is 5.5 simulation seconds: shorter than one trip).
    """
    factor = float(sim_slowdown)
    if not math.isfinite(factor) or factor <= 0.0:
        raise ValueError('sim_slowdown must be a number > 0, got %r' % sim_slowdown)
    return {name: value * factor for name, value in EXPLORATION_WALL_CLOCK_PARAMS.items()}


def exploration_parameters(mode: MappingMode, sim_slowdown: float) -> Dict[str, object]:
    """Parameters the launch gives exploration_server: the scaled budgets and `map_loaded` (003-R06, R13): with a
    saved map the map is complete, so `explored` starts true; with SLAM it starts false."""
    return {'map_loaded': mode is MappingMode.MAP_FILE, **exploration_timeouts(sim_slowdown)}


def recorded_start_pose(rooms_path: str, log: Logger = null_logger) -> Optional[Pose]:
    """003-R30: the start pose (x, y, yaw in frame map) saved with the map, or None when there is none."""
    if not os.path.isfile(rooms_path):
        log('no rooms file %s: no recorded start pose' % rooms_path)
        return None
    pose = read_rooms(rooms_path).start_pose
    if pose is None or len(pose) != 3:
        log('%s records no start pose' % rooms_path)
        return None
    return pose


def static_transform_arguments(pose: Pose, parent: str = 'map', child: str = 'my_robot_odom') -> Tuple[str, ...]:
    """003-R06, R30: `static_transform_publisher` arguments for map -> odom. The odometry starts at zero on the
    robot's start pose, so the transform is that pose itself."""
    x, y, yaw = pose
    return ('--x', repr(float(x)), '--y', repr(float(y)), '--z', '0.0',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', repr(float(yaw)),
            '--frame-id', parent, '--child-frame-id', child)
