"""Pure core of the ingestion service (009b-R11): no MQTT, no boto3, no clock, no logging backend.

handle() takes one MQTT message and the three injected collaborators:
  store.put(bucket, key, data: bytes)         object store (MinIO)
  index.get(robot_id, stamp_event) -> bool    True when the index item exists
  index.put_if_absent(item: dict) -> bool     False when the item already exists (conditional put)
  validator(obj) -> list[str]                 validation errors, empty when valid
Order (crash safe, see ingest.py for the acknowledgement): a duplicate is detected by the index lookup first and then
changes nothing (no store write); otherwise raw object first, then the conditional index put. A crash between the two
leaves a raw object without an index item, and the redelivered message completes it. A lost race on the conditional put
is also a duplicate.
"""
import json
import re
import uuid

RAW_BUCKET = "stuck-raw"
REJECTED_BUCKET = "stuck-rejected"
MAX_PAYLOAD_BYTES = 256 * 1024
_TOPIC = re.compile(r"^vacuum/([a-z0-9_-]{1,32})/stuck/v1$")

STORED, DUPLICATE, REJECTED = "stored", "duplicates", "rejected"


def stamp_event(stamp: float, event_id: str) -> str:
    """Sort key: stamp zero-padded so that string order is time order (microsecond resolution)."""
    return f"{stamp:020.6f}#{event_id}"


def _reject(store, payload: bytes, errors, now_iso: str, uuid_fn) -> str:
    text = payload.decode("utf-8", errors="replace")
    doc = {"errors": list(errors), "received_at": now_iso, "payload": text[:MAX_PAYLOAD_BYTES]}
    store.put(REJECTED_BUCKET, f"{uuid_fn().hex}.json", json.dumps(doc, ensure_ascii=False).encode("utf-8"))
    return REJECTED


def handle(topic: str, payload: bytes, store, index, validator, now_iso: str, uuid_fn=uuid.uuid4) -> str:
    """Returns STORED, DUPLICATE or REJECTED. Raises on a store or index failure (the caller must not acknowledge)."""
    if len(payload) > MAX_PAYLOAD_BYTES:
        return _reject(store, payload[:1024], [f"payload larger than {MAX_PAYLOAD_BYTES} bytes"], now_iso, uuid_fn)
    try:
        event = json.loads(payload.decode("utf-8"))
    except (UnicodeDecodeError, ValueError) as exc:
        return _reject(store, payload, [f"not UTF-8 JSON: {exc}"], now_iso, uuid_fn)
    errors = list(validator(event))
    m = _TOPIC.match(topic)
    if not m:
        errors.append(f"unexpected topic {topic!r}")
    elif isinstance(event, dict) and event.get("robot_id") != m.group(1):
        errors.append(f"robot_id {event.get('robot_id')!r} differs from the topic segment {m.group(1)!r}")
    if errors:
        return _reject(store, payload, errors, now_iso, uuid_fn)

    robot_id, event_id = event["robot_id"], event["event_id"]
    sort_key = stamp_event(event["stamp"], event_id)
    if index.get(robot_id, sort_key):
        return DUPLICATE
    key = f"{robot_id}/{event_id}.json"
    store.put(RAW_BUCKET, key, payload)
    item = {"robot_id": robot_id, "stamp_event": sort_key, "event_id": event_id, "robot": event["robot"],
            "cause": event["cause"], "stamp": event["stamp"], "raw_key": f"{RAW_BUCKET}/{key}", "received_at": now_iso}
    return STORED if index.put_if_absent(item) else DUPLICATE
