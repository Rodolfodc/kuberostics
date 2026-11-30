"""Unit tests of ingest_core with fakes (009b-R11). Run: pytest deploy/cloud/ingestion (needs jsonschema)."""
import json
import os
import pathlib
import uuid

import jsonschema
import pytest

import ingest_core as core


def _schema_path():
    env = os.environ.get("VACUUM_CONTRACT_DIR")
    if env:
        return pathlib.Path(env) / "schemas" / "stuck_event.v1.schema.json"
    for p in pathlib.Path(__file__).resolve().parents:
        c = p / "specs" / "000-system" / "contracts" / "schemas" / "stuck_event.v1.schema.json"
        if c.exists():
            return c
    raise FileNotFoundError("stuck_event.v1.schema.json")


SCHEMA = json.loads(_schema_path().read_text())
_V = jsonschema.Draft202012Validator(SCHEMA)


def validator(obj):
    return [e.message for e in _V.iter_errors(obj)]


class FakeStore:
    def __init__(self):
        self.objects, self.puts, self.fail = {}, 0, False

    def put(self, bucket, key, data):
        if self.fail:
            raise OSError("store down")
        self.puts += 1
        self.objects[(bucket, key)] = data


class FakeIndex:
    def __init__(self):
        self.items, self.fail, self.race = {}, False, False

    def get(self, robot_id, sk):
        return (robot_id, sk) in self.items

    def put_if_absent(self, item):
        if self.fail:
            raise OSError("index down")
        k = (item["robot_id"], item["stamp_event"])
        if k in self.items or self.race:
            return False
        self.items[k] = item
        return True


def event(**kw):
    e = {"schema": "vacuum-stuck-event/1", "event_id": "ab" * 16, "robot_id": "robot1", "robot": "myrobot",
         "stamp": 12.5, "cause": "NO_PROGRESS", "pose": {"frame": "map", "x": 1.0, "y": 2.0, "yaw": 0.5},
         "scan": {"angle_min": -1.0, "angle_increment": 0.01, "range_max": 5.0, "ranges": [1.0, None, 2.0]}}
    e.update(kw)
    return e


TOPIC = "vacuum/robot1/stuck/v1"
NOW = "2026-11-30T00:00:00Z"


def run(payload, store, index, topic=TOPIC):
    return core.handle(topic, payload, store, index, validator, NOW, lambda: uuid.UUID(int=7))


def test_valid_event_is_stored_and_indexed():
    s, i = FakeStore(), FakeIndex()
    assert run(json.dumps(event()).encode(), s, i) == core.STORED
    assert ("stuck-raw", f"robot1/{'ab' * 16}.json") in s.objects
    (item,) = i.items.values()
    assert item["stamp_event"] == "0000000000012.500000#" + "ab" * 16
    assert item["cause"] == "NO_PROGRESS" and item["raw_key"].startswith("stuck-raw/robot1/")


def test_duplicate_changes_nothing():
    s, i = FakeStore(), FakeIndex()
    p = json.dumps(event()).encode()
    run(p, s, i)
    puts, items = s.puts, dict(i.items)
    assert run(p, s, i) == core.DUPLICATE
    assert s.puts == puts and i.items == items   # zero store writes, index untouched


def test_lost_race_on_conditional_put_is_a_duplicate():
    s, i = FakeStore(), FakeIndex()
    i.race = True
    assert run(json.dumps(event()).encode(), s, i) == core.DUPLICATE


def test_redelivery_after_crash_between_raw_and_index_completes_the_index():
    s, i = FakeStore(), FakeIndex()
    p = json.dumps(event()).encode()
    i.fail = True
    with pytest.raises(OSError):
        run(p, s, i)
    assert s.objects and not i.items
    i.fail = False
    assert run(p, s, i) == core.STORED and len(i.items) == 1


def test_store_failure_raises_and_indexes_nothing():
    s, i = FakeStore(), FakeIndex()
    s.fail = True
    with pytest.raises(OSError):
        run(json.dumps(event()).encode(), s, i)
    assert not i.items


@pytest.mark.parametrize("payload", [
    b"not json", b"\xff\xfe", json.dumps(event(cause="OTHER")).encode(), json.dumps({"x": 1}).encode(),
    json.dumps(event(event_id="short")).encode(), json.dumps([1, 2]).encode(),
])
def test_invalid_payload_is_rejected_with_the_errors(payload):
    s, i = FakeStore(), FakeIndex()
    assert run(payload, s, i) == core.REJECTED
    assert not i.items
    ((bucket, key), data), = s.objects.items()
    assert bucket == "stuck-rejected" and key == f"{uuid.UUID(int=7).hex}.json"
    assert json.loads(data)["errors"]


def test_robot_id_must_match_topic():
    s, i = FakeStore(), FakeIndex()
    assert run(json.dumps(event()).encode(), s, i, topic="vacuum/other/stuck/v1") == core.REJECTED
    assert not i.items
    assert run(json.dumps(event()).encode(), s, i, topic="vacuum/robot1/other") == core.REJECTED


def test_oversized_payload_is_rejected_without_parsing():
    s, i = FakeStore(), FakeIndex()
    assert run(b"x" * (core.MAX_PAYLOAD_BYTES + 1), s, i) == core.REJECTED
    assert len(next(iter(s.objects.values()))) < 4096


def test_null_ranges_and_missing_scan_metadata_are_valid():
    e = event(scan={"angle_min": None, "angle_increment": None, "range_max": None, "ranges": []})
    assert run(json.dumps(e).encode(), FakeStore(), FakeIndex()) == core.STORED


def test_sort_key_orders_by_time():
    a, b = core.stamp_event(9.0, "a" * 32), core.stamp_event(10.0, "a" * 32)
    assert a < b
