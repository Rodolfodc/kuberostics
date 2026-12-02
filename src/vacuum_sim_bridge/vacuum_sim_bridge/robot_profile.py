"""Per-robot profile files (spec 011, D-36): load, validate and resolve `config/robots/<name>.yaml`.

Pure Python (no ROS imports). A profile is a ROS 2 parameters file with one `/**` block whose `ros__parameters`
hold exactly the keys of `RobotProfile` (the `sim_bridge` block of topics.yaml, minus the connection keys
`zmq_host`, `zmq_port` and `atomic_wheel_write`, which belong to the deployment, not to the robot) plus the
profile-only key `robot_radius_m`, which the bridges do not declare: the launch files read it and hand it to
`coverage_server` and to the Nav2 costmaps. The allowed keys come from `profile_fields()`, so this validator and the
nodes cannot drift apart.
"""
import os
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional

import yaml

from vacuum_sim_bridge.dock_profile import DockProfile, DockProfileError, split_dock_keys
from vacuum_sim_bridge.profile import profile_fields

PROFILE_ONLY_KEYS = ('robot_radius_m',)
DEFAULT_ROBOT = 'myrobot'
_LENGTHS = {'laser_xyz': 3, 'camera_xyz': 3, 'camera_quat': 4}


class ProfileError(ValueError):
    """The profile file is missing, malformed, or has wrong keys or types."""


@dataclass(frozen=True)
class LoadedProfile:
    values: Dict[str, object]     # the RobotProfile keys, lists for the tuple fields (as in the YAML)
    robot_radius_m: float
    path: str
    dock: Optional[DockProfile] = None     # the optional `dock.*` block (spec 012, D-37); None without it


def default_config_dir() -> str:
    """`<share>/vacuum_sim_bridge/config/robots` when installed, else the source tree next to this package."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('vacuum_sim_bridge'), 'config', 'robots')
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'robots')


def available_robots(config_dir: Optional[str] = None) -> List[str]:
    config_dir = config_dir or default_config_dir()
    if not os.path.isdir(config_dir):
        return []
    return sorted(f[:-5] for f in os.listdir(config_dir) if f.endswith('.yaml'))


def profile_path(robot: str, config_dir: Optional[str] = None) -> str:
    """Path of the profile of `robot`; ProfileError listing the available names when it does not exist."""
    config_dir = config_dir or default_config_dir()
    path = os.path.join(config_dir, f'{robot}.yaml')
    if not robot or os.sep in robot or not os.path.isfile(path):
        raise ProfileError(f'unknown robot {robot!r}; available: {", ".join(available_robots(config_dir)) or "none"}')
    return path


def resolve_params_file(robot: str, params_file: str = '', config_dir: Optional[str] = None,
                        log: Optional[Callable[[str], None]] = None) -> str:
    """The parameters file the bridges use (011-R01): `params_file` when not empty (`robot` then only names the
    robot for logs), else the profile of `robot`; fails with the list of names for an unknown robot."""
    if params_file:
        if log:
            log(f'robot {robot}: params_file {params_file} overrides the profile')
        return params_file
    path = profile_path(robot, config_dir)
    if log:
        log(f'robot {robot}: profile {path}')
    return path


def _type_ok(value, default) -> bool:
    if isinstance(default, bool):
        return isinstance(value, bool)
    if isinstance(default, int):
        return isinstance(value, int) and not isinstance(value, bool)
    if isinstance(default, float):
        return isinstance(value, (int, float)) and not isinstance(value, bool)
    if isinstance(default, str):
        return isinstance(value, str)
    if isinstance(default, tuple):
        return (isinstance(value, (list, tuple)) and len(value) == len(default)
                and all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in value))
    return False


def validate(params: dict, source: str = 'profile') -> LoadedProfile:
    """Checks a `ros__parameters` dict (011-R02): exactly the RobotProfile keys plus robot_radius_m, right types,
    robot_radius_m > 0, drive_mode known; plus the optional all-or-nothing `dock.*` block (012, D-37)."""
    params, dock_keys = split_dock_keys(params)
    dock = _validate_dock(dock_keys, source)
    fields = dict(profile_fields())
    expected = set(fields) | set(PROFILE_ONLY_KEYS)
    missing, extra = sorted(expected - set(params)), sorted(set(params) - expected)
    if missing or extra:
        raise ProfileError(f'{source}: missing keys {missing}, unknown keys {extra}')
    for key, default in fields.items():
        if not _type_ok(params[key], default):
            raise ProfileError(f'{source}: {key} must be {type(default).__name__}'
                               f'{" of " + str(len(default)) if isinstance(default, tuple) else ""}, '
                               f'got {params[key]!r}')
    radius = params['robot_radius_m']
    if not _type_ok(radius, 0.0) or radius <= 0.0:
        raise ProfileError(f'{source}: robot_radius_m must be a number > 0, got {radius!r}')
    from vacuum_sim_bridge.wheel_core import DRIVE_MODES
    if params['drive_mode'] not in DRIVE_MODES:
        raise ProfileError(f'{source}: drive_mode must be one of {DRIVE_MODES}, got {params["drive_mode"]!r}')
    values = {k: (list(params[k]) if isinstance(d, tuple) else params[k]) for k, d in fields.items()}
    return LoadedProfile(values, float(radius), source, dock)


def _validate_dock(dock_keys: dict, source: str) -> Optional[DockProfile]:
    if not dock_keys:
        return None
    try:
        return DockProfile.from_dock_keys(dock_keys)
    except DockProfileError as exc:
        raise ProfileError(f'{source}: {exc}') from exc


def load_profile(path: str, log: Optional[Callable[[str], None]] = None) -> LoadedProfile:
    """Loads and validates one profile file (011-R05); ProfileError on any problem."""
    try:
        with open(path) as f:
            doc = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as exc:
        raise ProfileError(f'{path}: cannot read ({exc})') from exc
    try:
        block = doc['/**']['ros__parameters']
        if set(doc) != {'/**'} or set(doc['/**']) != {'ros__parameters'} or not isinstance(block, dict):
            raise TypeError
    except (TypeError, KeyError) as exc:
        raise ProfileError(f'{path}: expected a single "/**" block with ros__parameters') from exc
    loaded = validate(block, path)
    if log:
        log(f'profile {path}: drive_mode {loaded.values["drive_mode"]}, robot_radius_m {loaded.robot_radius_m}')
    return loaded


def robot_radius_m(robot: str, params_file: str = '', config_dir: Optional[str] = None,
                   log: Optional[Callable[[str], None]] = None) -> float:
    """robot_radius_m for the launch hand-off: from `params_file` when it carries the key, else from the profile
    of `robot`. A custom params_file without the key (a plain bridge override file) falls back to the profile."""
    if params_file:
        try:
            block = yaml.safe_load(open(params_file))['/**']['ros__parameters']
            if 'robot_radius_m' in block:
                return float(block['robot_radius_m'])
        except (OSError, yaml.YAMLError, KeyError, TypeError):
            pass
    return load_profile(profile_path(robot, config_dir), log).robot_radius_m
