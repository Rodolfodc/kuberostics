"""Stuck event -> trap.v1 scenario (009b-R12). Pure: no I/O, no clock, so the same event always gives byte-identical output."""
import math

LASER_OFFSET_X = {"myrobot": 0.0, "p3dx": 0.0776}   # laser frame origin ahead of the robot origin, m (spec 011)
DISC_RADIUS_M = 0.02
MIN_BEAMS = 5
LIMIT_M = 3.0   # trap.v1 coordinate bound


def event_to_trap(event: dict, trap_radius_m: float = 2.0, max_discs: int = 200, offsets: dict = None):
    """Returns (trap, None) or (None, reason) with reason in unknown_robot, no_scan_meta, few_beams."""
    offsets = LASER_OFFSET_X if offsets is None else offsets
    robot = event["robot"]
    if robot not in offsets:
        return None, "unknown_robot"
    scan = event["scan"]
    a0, da = scan.get("angle_min"), scan.get("angle_increment")
    if a0 is None or da is None:
        return None, "no_scan_meta"
    dx = offsets[robot]
    pts = []
    for i, r in enumerate(scan["ranges"]):
        if r is None or not math.isfinite(r) or r <= 0 or r > trap_radius_m:
            continue
        a = a0 + i * da
        x, y = r * math.cos(a) + dx, r * math.sin(a)
        if abs(x) <= LIMIT_M and abs(y) <= LIMIT_M:
            pts.append((x, y))
    if len(pts) < MIN_BEAMS:
        return None, "few_beams"
    if len(pts) > max_discs:   # evenly spaced pick, keeps the first and the last beam
        step = (len(pts) - 1) / (max_discs - 1)
        pts = [pts[round(k * step)] for k in range(max_discs)]
    event_id = event["event_id"]
    return {
        "schema": "vacuum-trap/1",
        "trap_id": f"stuck_{event_id}",
        "source": "stuck_event",
        "robot": robot,
        "class_hint": "unknown",
        "rear_unknown": True,
        "obstacles": [{"type": "disc", "x": round(x, 4), "y": round(y, 4), "r": DISC_RADIUS_M} for x, y in pts],
        "description": f"stuck event {event['cause']} of robot {event['robot_id']}",
        "origin_event_id": event_id,
    }, None


def run(store, validate, trap_radius_m=2.0, max_discs=200, offsets=None, log=print) -> dict:
    """Idempotent pass. store.list_events() -> iterable of keys; store.get_event(key) -> dict; store.has_trap(trap_id) -> bool;
    store.put_trap(trap_id, trap). validate(trap) -> list of errors. Returns the counts (also logged as one JSON-able dict)."""
    counts = {"events": 0, "written": 0, "existing": 0, "unknown_robot": 0, "no_scan_meta": 0, "few_beams": 0, "invalid": 0}
    for key in store.list_events():
        counts["events"] += 1
        event = store.get_event(key)
        trap_id = f"stuck_{event['event_id']}"
        if store.has_trap(trap_id):
            counts["existing"] += 1
            continue
        trap, reason = event_to_trap(event, trap_radius_m, max_discs, offsets)
        if trap is None:
            counts[reason] += 1
            continue
        errors = validate(trap)
        if errors:
            counts["invalid"] += 1
            log(f"invalid trap {trap_id}: {errors[:3]}")
            continue
        store.put_trap(trap_id, trap)
        counts["written"] += 1
    return counts
