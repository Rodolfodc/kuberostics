"""The `dock` block of a robot profile (spec 012, D-37): numbers of the charging base, as `dock.*` keys.

Pure Python (no ROS imports). The block is optional in a profile file (the P3-DX has no scene dock) but all or nothing:
every `dock.*` key or none. One reader serves the scene script, the beacon bridge, the pose estimator and the generated
`opennav_docking` dock database, so they cannot drift apart. Every pose of the block is in the `frame_id` frame (the
odometry frame, which starts at the docked pose, 012-R27), derived from the measured start pose by `world_to_map`
(Q-29); the `world_*` keys only document the scene.
"""
import math
from dataclasses import dataclass, fields
from typing import Any, Dict, Iterator, List, Tuple

DOCK_PREFIX = 'dock.'


class DockProfileError(ValueError):
    """The dock keys are incomplete, unknown or invalid."""


@dataclass(frozen=True)
class DockProfile:
    frame_id: str = 'my_robot_odom'       # the start frame (012-R27): the dock does not follow the SLAM correction
    x: float = 0.170                      # beam origin in frame_id
    y: float = 0.0
    yaw: float = math.pi                  # direction the beam points, out of the dock
    beam_half_angle_deg: float = 7.0
    beam_range_m: float = 2.0
    contact_distance_m: float = 0.10
    docked_base_x: float = 0.0            # base pose when docked, in frame_id; yaw = direction of travel into the dock
    docked_base_y: float = 0.0
    docked_base_yaw: float = 0.0
    world_x: float = 4.100                # beam origin in the CoppeliaSim world (documentation of the scene)
    world_y: float = 5.386
    world_yaw: float = -math.pi           # yaw of the dock object (-180 deg)
    world_base_x: float = 4.100           # docked base in the world: the recorded start pose
    world_base_y: float = 5.216
    world_base_yaw: float = math.pi / 2
    staging_distance_m: float = 1.0
    undock_distance_m: float = 1.0
    pocket_width_m: float = 0.59
    arrival_radius_m: float = 0.15
    sensor_forward_m: float = 0.09
    scene_path: str = '/chargingBase'
    sensor_path: str = '/myRobot/dockingSensor'
    strength_signal: str = 'StrengthSignal'
    angle_signal: str = 'RelativeAngle'
    rate_hz: float = 10.0

    @classmethod
    def from_params(cls, params: Dict[str, Any]) -> 'DockProfile':
        """Reads the `dock.*` keys of a `ros__parameters` dict; DockProfileError for missing or invalid keys."""
        _, dock = split_dock_keys(params)
        return cls.from_dock_keys(dock)

    @classmethod
    def from_dock_keys(cls, dock: Dict[str, Any]) -> 'DockProfile':
        check_keys(dock)
        profile = cls(**{k[len(DOCK_PREFIX):]: v for k, v in dock.items()})
        profile.validate()
        return profile

    def validate(self) -> None:
        for key, default in dock_fields():
            value = getattr(self, key[len(DOCK_PREFIX):])
            if not _type_ok(value, default):
                raise DockProfileError(f'{key} must be {type(default).__name__}, got {value!r}')
        if not self.frame_id:
            raise DockProfileError('dock.frame_id must not be empty')
        for name in ('beam_range_m', 'staging_distance_m', 'undock_distance_m', 'pocket_width_m', 'rate_hz'):
            if getattr(self, name) <= 0.0:
                raise DockProfileError(f'dock.{name} must be > 0, got {getattr(self, name)!r}')
        if not 0.0 < self.contact_distance_m < self.beam_range_m:
            raise DockProfileError(f'dock.contact_distance_m must be inside (0, beam_range_m), '
                                   f'got {self.contact_distance_m!r}')

    def database_entry(self) -> Dict[str, Any]:
        """The `opennav_docking` dock database entry: the docked base pose in `frame_id`."""
        return {'type': 'beacon_dock', 'frame': self.frame_id,
                'pose': [self.docked_base_x, self.docked_base_y, self.docked_base_yaw]}

    def staging_offset(self) -> float:
        """`staging_x_offset` of the plugin: negative is behind the dock pose (to be confirmed, spec 012)."""
        return -self.staging_distance_m

    def contact_strength(self) -> float:
        return 1.0 - self.contact_distance_m / self.beam_range_m


def dock_fields() -> Iterator[Tuple[str, Any]]:
    for f in fields(DockProfile):
        yield DOCK_PREFIX + f.name, f.default


def split_dock_keys(params: Dict[str, Any]) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """(other keys, dock.* keys)."""
    rest = {k: v for k, v in params.items() if not k.startswith(DOCK_PREFIX)}
    return rest, {k: v for k, v in params.items() if k.startswith(DOCK_PREFIX)}


def check_keys(dock: Dict[str, Any]) -> None:
    expected = {k for k, _ in dock_fields()}
    missing, extra = sorted(expected - set(dock)), sorted(set(dock) - expected)
    if missing or extra:
        raise DockProfileError(f'dock.* keys: missing {missing}, unknown {extra}')


def _type_ok(value, default) -> bool:
    if isinstance(default, str):
        return isinstance(value, str)
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def world_to_map(world_pose: Tuple[float, float, float], start_pose: Tuple[float, float, float]
                 ) -> Tuple[float, float, float]:
    """Pose in the `map` frame of a world pose, when `map` is the recorded start pose (003-R30: static identity from
    the start pose): the translation by the start position, then the rotation by minus the start heading."""
    dx, dy = world_pose[0] - start_pose[0], world_pose[1] - start_pose[1]
    c, s = math.cos(start_pose[2]), math.sin(start_pose[2])
    return (dx * c + dy * s, -dx * s + dy * c, wrap_angle(world_pose[2] - start_pose[2]))


def as_list(profile: DockProfile) -> List[Tuple[str, Any]]:
    return [(DOCK_PREFIX + f.name, getattr(profile, f.name)) for f in fields(DockProfile)]
