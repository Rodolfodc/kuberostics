"""009b-R03: the spool record built from a StuckEvent, validated with the committed JSON Schema."""
import json
import math

import pytest

from vacuum_cloud_sync.payload import SCHEMA_ID, encode_ranges, event_record, yaw_from_quaternion

SCAN = {'angle_min': -1.5, 'angle_increment': 0.01, 'range_max': 10.0}


def make(**kw):
    args = dict(stamp_s=12.5, cause='NO_PROGRESS', pose=(1.0, -2.0, 0.5), frame='map', scan_meta=SCAN,
                ranges=[1.0, 2.0], robot_id='robot1', robot='myrobot', uuid_fn=lambda: 'a' * 32)
    args.update(kw)
    return event_record(**args)


def test_009b_R03_record_validates_against_the_schema(stuck_validator):
    record = make()
    stuck_validator.validate(json.loads(json.dumps(record, allow_nan=False)))
    assert record['schema'] == SCHEMA_ID == 'vacuum-stuck-event/1'
    assert record['pose'] == {'frame': 'map', 'x': 1.0, 'y': -2.0, 'yaw': 0.5}
    assert record['scan']['range_max'] == 10.0


def test_009b_R03_inf_nan_zero_and_negative_ranges_become_null(stuck_validator):
    record = make(ranges=[1.0, math.inf, -math.inf, math.nan, 0.0, -1.0, 3.5])
    assert record['scan']['ranges'] == [1.0, None, None, None, None, None, 3.5]
    text = json.dumps(record, allow_nan=False)          # raises on a non-finite value
    assert 'Infinity' not in text and 'NaN' not in text
    stuck_validator.validate(json.loads(text))


def test_009b_R03_encode_ranges_keeps_order_and_length():
    assert encode_ranges([0.5, float('inf')]) == [0.5, None]
    assert encode_ranges([]) == []


def test_009b_R03_no_scan_seen_gives_null_metadata_and_still_validates(stuck_validator):
    record = make(scan_meta=None)
    assert record['scan'] == {'angle_min': None, 'angle_increment': None, 'range_max': None, 'ranges': [1.0, 2.0]}
    stuck_validator.validate(record)


def test_009b_R03_non_finite_scan_metadata_becomes_null(stuck_validator):
    record = make(scan_meta={'angle_min': math.nan, 'angle_increment': 0.01, 'range_max': math.inf})
    assert record['scan']['angle_min'] is None and record['scan']['range_max'] is None
    stuck_validator.validate(json.loads(json.dumps(record, allow_nan=False)))


def test_009b_R03_empty_scan_is_allowed(stuck_validator):
    stuck_validator.validate(make(ranges=[]))


def test_009b_R03_event_id_is_a_fresh_uuid4_hex_by_default(stuck_validator):
    a, b = make(uuid_fn=None), make(uuid_fn=None)
    assert a['event_id'] != b['event_id'] and len(a['event_id']) == 32
    stuck_validator.validate(a)


def test_009b_R03_more_than_2048_beams_are_decimated_with_the_increment_scaled(stuck_validator):
    record = make(ranges=[1.0] * 5000)
    assert len(record['scan']['ranges']) <= 2048
    stride = math.ceil(5000 / 2048)
    assert record['scan']['angle_increment'] == pytest.approx(0.01 * stride)
    stuck_validator.validate(record)


@pytest.mark.parametrize('kw', [
    {'cause': 'OTHER'}, {'pose': (math.nan, 0.0, 0.0)}, {'pose': (0.0, math.inf, 0.0)},
    {'robot_id': 'Bad Id'}, {'robot': 'my-robot'}, {'stamp_s': math.nan}])
def test_009b_R03_invalid_input_raises_value_error(kw):
    with pytest.raises(ValueError):
        make(**kw)


def test_009b_R03_negative_stamp_is_clamped_to_zero(stuck_validator):
    record = make(stamp_s=-0.0001)
    assert record['stamp'] == 0.0
    stuck_validator.validate(record)


def test_009b_R03_yaw_from_quaternion_matches_known_angles():
    assert yaw_from_quaternion(0, 0, 0, 1) == pytest.approx(0.0)
    assert yaw_from_quaternion(0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)) == pytest.approx(math.pi / 2)
    assert -math.pi <= yaw_from_quaternion(0, 0, 1, 0) <= math.pi
    assert yaw_from_quaternion(0, 0, 0, 0) == 0.0          # degenerate quaternion
