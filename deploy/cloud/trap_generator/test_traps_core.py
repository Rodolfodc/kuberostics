"""Unit tests of the trap generator (009b-R12, R13). Run: pytest deploy/cloud/trap_generator (needs jsonschema)."""
import copy
import hashlib
import json
import math
import os
import pathlib

import jsonschema
import pytest

import split
import traps_core as core

HERE = pathlib.Path(__file__).resolve().parent


def _schemas():
    env = os.environ.get("VACUUM_CONTRACT_DIR")
    roots = [pathlib.Path(env)] if env else [p / "specs" / "000-system" / "contracts" for p in HERE.parents]
    for r in roots:
        if (r / "schemas" / "trap.v1.schema.json").exists():
            return r / "schemas"
    raise FileNotFoundError("schemas")


TRAP_V = jsonschema.Draft202012Validator(json.loads((_schemas() / "trap.v1.schema.json").read_text()))
EVENT_V = jsonschema.Draft202012Validator(json.loads((_schemas() / "stuck_event.v1.schema.json").read_text()))


def validate(t):
    return [e.message for e in TRAP_V.iter_errors(t)]


def event(ranges=None, robot="myrobot", **scan):
    e = {"schema": "vacuum-stuck-event/1", "event_id": "cd" * 16, "robot_id": "robot1", "robot": robot, "stamp": 3.0,
         "cause": "BUMPER", "pose": {"frame": "map", "x": 0.0, "y": 0.0, "yaw": 0.0},
         "scan": {"angle_min": -math.pi / 2, "angle_increment": math.pi / 180, "range_max": 5.0,
                  "ranges": ranges if ranges is not None else [1.0] * 181}}
    e["scan"].update(scan)
    assert not list(EVENT_V.iter_errors(e))
    return e


def test_output_is_valid_and_geometry_is_right():
    t, why = core.event_to_trap(event([1.0] * 5, angle_min=0.0, angle_increment=math.pi / 2))
    assert why is None and not validate(t)
    assert t["trap_id"] == "stuck_" + "cd" * 16 and t["origin_event_id"] == "cd" * 16
    assert t["class_hint"] == "unknown" and t["rear_unknown"] is True and t["source"] == "stuck_event"
    first, second = t["obstacles"][0], t["obstacles"][1]
    assert (first["x"], first["y"]) == (1.0, 0.0) and first["r"] == 0.02
    assert second["x"] == pytest.approx(0.0, abs=1e-4) and second["y"] == pytest.approx(1.0)


def test_laser_offset_of_the_profile_is_added():
    t, _ = core.event_to_trap(event([1.0] * 5, robot="p3dx", angle_min=0.0, angle_increment=0.0))
    assert t["obstacles"][0]["x"] == pytest.approx(1.0776)
    assert not validate(t)


def test_far_and_null_and_nonpositive_beams_are_dropped():
    r = [None, 0.0, -1.0, float("inf"), 2.5, 2.0, 1.0, 1.0, 1.0, 1.0, 1.0]
    t, _ = core.event_to_trap(event(r))
    assert len(t["obstacles"]) == 6   # 2.0 is kept (<= radius), 2.5 is not
    t2, _ = core.event_to_trap(event(r), trap_radius_m=1.0)
    assert len(t2["obstacles"]) == 5


def test_downsampled_to_at_most_200_and_still_valid():
    t, _ = core.event_to_trap(event([1.0] * 1000, angle_increment=0.001))
    assert len(t["obstacles"]) == 200 and not validate(t)
    t3, _ = core.event_to_trap(event([1.0] * 181), max_discs=50)
    assert len(t3["obstacles"]) == 50


@pytest.mark.parametrize("ev,reason", [
    (event(robot="mystery"), "unknown_robot"),
    (event(angle_min=None), "no_scan_meta"),
    (event(angle_increment=None), "no_scan_meta"),
    (event([1.0] * 4), "few_beams"),
    (event([]), "few_beams"),
    (event([None] * 50), "few_beams"),
    (event([9.0] * 50), "few_beams"),
])
def test_skip_rules(ev, reason):
    assert core.event_to_trap(ev) == (None, reason)


def test_output_is_deterministic():
    a = json.dumps(core.event_to_trap(event())[0], sort_keys=True)
    assert a == json.dumps(core.event_to_trap(copy.deepcopy(event()))[0], sort_keys=True)


class FakeStore:
    def __init__(self, events):
        self.events, self.traps, self.puts = events, {}, 0

    def list_events(self):
        return list(self.events)

    def get_event(self, key):
        return self.events[key]

    def has_trap(self, tid):
        return tid in self.traps

    def put_trap(self, tid, trap):
        self.puts += 1
        self.traps[tid] = json.dumps(trap, sort_keys=True)


def test_run_is_idempotent_and_counts_skips():
    good, bad = event(), event(robot="mystery")
    bad["event_id"] = "ee" * 16
    s = FakeStore({"a": good, "b": bad})
    c1 = core.run(s, validate)
    assert c1["written"] == 1 and c1["unknown_robot"] == 1 and c1["events"] == 2
    snapshot = dict(s.traps)
    c2 = core.run(s, validate)
    assert c2["written"] == 0 and c2["existing"] == 1 and s.traps == snapshot and s.puts == 1


def test_run_counts_invalid_output_instead_of_writing_it():
    s = FakeStore({"a": event()})
    c = core.run(s, lambda t: ["nope"], log=lambda m: None)
    assert c["invalid"] == 1 and not s.traps


def test_split_rule_and_vectors():
    vec = json.loads((HERE / "split_vectors.json").read_text())["vectors"]
    assert len(vec) > 30
    for v in vec:
        assert hashlib.sha256(v["trap_id"].encode()).hexdigest()[0] == v["first_hex"]
        assert split.is_heldout(v["trap_id"]) is v["heldout"]
    assert any(v["heldout"] for v in vec) and not all(v["heldout"] for v in vec)
    assert split.is_heldout("x") == (hashlib.sha256(b"x").hexdigest()[0] in "def")
