"""Spool record of one stuck event (spec 009b-R03). Pure: no ROS imports, no I/O.

The record is what goes on the wire as UTF-8 JSON, so it must survive `json.dumps(..., allow_nan=False)`: every
non-finite number is written as null. Validated against `stuck_event.v1.schema.json` by the tests.
"""
import math
import re
import uuid
from typing import Callable, Optional, Sequence

SCHEMA_ID = 'vacuum-stuck-event/1'
CAUSES = ('NO_PROGRESS', 'BUMPER')
MAX_RANGES = 2048                                   # maxItems of the schema
_ROBOT_ID = re.compile(r'^[a-z0-9_-]{1,32}$')
_ROBOT = re.compile(r'^[a-z0-9_]{1,32}$')


def valid_robot_id(value: str) -> bool:
    return bool(_ROBOT_ID.match(value or ''))


def valid_robot(value: str) -> bool:
    return bool(_ROBOT.match(value or ''))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Yaw (rad, -pi..pi) of a quaternion; 0 for the degenerate all-zero one (D-17: no Pose2D)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def encode_ranges(ranges: Sequence[float]) -> list:
    """Same length and order; inf, -inf, NaN and values <= 0 become None (JSON null)."""
    return [float(r) if math.isfinite(r) and r > 0.0 else None for r in ranges]


def _finite_or_none(value) -> Optional[float]:
    return float(value) if value is not None and math.isfinite(value) else None


def event_record(stamp_s: float, cause: str, pose: Sequence[float], frame: str, scan_meta: Optional[dict],
                 ranges: Sequence[float], robot_id: str, robot: str,
                 uuid_fn: Optional[Callable[[], str]] = None, spooled_at: Optional[float] = None) -> dict:
    """The dict of one stuck event. `pose` is (x, y, yaw); `scan_meta` has angle_min, angle_increment and
    range_max of the last scan seen, or is None. Raises ValueError on input the schema would reject (the caller
    counts and drops it); more than 2048 beams are decimated by an integer stride with the increment scaled."""
    if cause not in CAUSES:
        raise ValueError(f'unknown cause {cause!r}')
    if not valid_robot_id(robot_id):
        raise ValueError(f'invalid robot_id {robot_id!r}')
    if not valid_robot(robot):
        raise ValueError(f'invalid robot {robot!r}')
    if not math.isfinite(stamp_s):
        raise ValueError('non-finite stamp')
    x, y, yaw = (float(v) for v in pose)
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        raise ValueError('non-finite pose')
    meta = scan_meta or {}
    angle_increment = _finite_or_none(meta.get('angle_increment'))
    encoded = encode_ranges(ranges)
    if len(encoded) > MAX_RANGES:
        stride = math.ceil(len(encoded) / MAX_RANGES)
        encoded = encoded[::stride]
        if angle_increment is not None:
            angle_increment *= stride
    record = {
        'schema': SCHEMA_ID,
        'event_id': (uuid_fn() if uuid_fn else uuid.uuid4().hex),
        'robot_id': robot_id,
        'robot': robot,
        'stamp': max(0.0, float(stamp_s)),
        'cause': cause,
        'pose': {'frame': frame, 'x': x, 'y': y, 'yaw': yaw},
        'scan': {'angle_min': _finite_or_none(meta.get('angle_min')), 'angle_increment': angle_increment,
                 'range_max': _finite_or_none(meta.get('range_max')), 'ranges': encoded},
    }
    if spooled_at is not None:
        record['spooled_at'] = float(spooled_at)
    return record
