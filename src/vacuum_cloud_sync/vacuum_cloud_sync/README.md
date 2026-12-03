# vacuum_cloud_sync (inner Python package)

Pure cores of the cloud sync plus the `cloud_sync` LifecycleNode that wires them.

## What it does

All logic is in small ROS-free classes with injected dependencies (publisher, HTTP getter, clock), tested with
pytest. `cloud_sync_node.py` only connects topics and timers to them. See `../README.md` for the interface.

## Layout

| File | Role | Main classes/functions | Pure or glue |
|---|---|---|---|
| `cloud_sync_node.py` | the `cloud_sync` node: lifecycle, subscriptions, worker thread, notifications, telemetry | `CloudSyncNode`, `read_secret`, `main` | ROS glue |
| `payload.py` | spool record of one stuck event (`vacuum-stuck-event/1`); non-finite numbers become null; more than 2048 beams are decimated | `event_record`, `encode_ranges`, `yaw_from_quaternion`, `valid_robot_id`, `valid_robot` | pure |
| `spool.py` | JSONL spool: bounded, drop-oldest, atomic rewrite, ack by `event_id`, torn last line repaired on load | `Spool` | pure (stdlib, thread-safe) |
| `sync_gate.py` | when an attempt is due: once on entering CHARGED, then every `period_s`, never two at once | `SyncGate` | pure |
| `sync_job.py` | one attempt: publish spool, then weights; result `ok`, `partial`, `failed`, `cancelled` | `run_attempt`, `AttemptResult` | pure (publisher, fetcher injected) |
| `mqtt_adapter.py` | paho wrapper: polls `is_connected` and `is_published` against deadlines and the cancel event | `MqttPublisher`, `make_client` | pure (paho imported lazily) |
| `weights.py` | conditional GET with `If-None-Match`, sha256 sidecar check, atomic write | `WeightsFetcher`, `WeightsResult`, `urllib_get` | pure (injected getter) |
| `paths.py` | default `policy_path` and spool dir from `ROS_HOME` | `resolve_policy_path`, `resolve_spool_dir` | pure |
| `__init__.py` | empty | | |

## How it works

| `run_attempt` outcome | When |
|---|---|
| `ok` | no publish failure and no weights failure or rejection |
| `partial` | something failed but at least one record was sent or weights were downloaded or not modified |
| `failed` | something failed and nothing was achieved |
| `cancelled` | the cancel event fired (mode left CHARGED, deactivate) |

| `WeightsFetcher.fetch` status | Meaning |
|---|---|
| `downloaded` | 200, checksum and format valid, files replaced |
| `not_modified` | 304 |
| `rejected` | sidecar missing, sha256 mismatch, not JSON or wrong format; nothing written |
| `failed` | network error, HTTP not 200, write error |

A stored ETag is used only when the policy file exists, otherwise a 304 would stick forever. The body is limited to 32 MiB.

## Tests

See `../test/README.md`.

## Specs and requirements

009b-R01 to R10, R20; D-32.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Spool append runs on the executor thread | no `fsync` there (009b-R08) | keep disk work small; rewrites only on drop or ack |
| Redirects on weights GET | `urllib_get` refuses to follow them (handler returns none) | give the final URL |
