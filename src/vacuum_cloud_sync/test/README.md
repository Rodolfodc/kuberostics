# test (vacuum_cloud_sync)

## What it does

Unit tests of the pure cores, node tests with a fake MQTT publisher and fake HTTP, and a structure test of the launch. No broker, no network, no simulator.

## Layout

| File | Role |
|---|---|
| `conftest.py` | fixtures: one module-scoped rclpy context (domain 232, localhost discovery; re-initialising rclpy in one domain is flaky) and the `stuck_event` JSON Schema validator (`VACUUM_CONTRACT_DIR` or walk up to `specs/000-system/contracts/schemas`) |

## Tests

| File | What it covers | Requirements |
|---|---|---|
| `test_payload.py` | record built from a `StuckEvent`, validated with `stuck_event.v1.schema.json` | 009b-R03 |
| `test_spool.py` | bound, drop-oldest, atomic ack, restart, torn line, threads | 009b-R02, R05 |
| `test_sync_gate.py` | when an attempt is due | 009b-R04 |
| `test_sync_job.py` | publish then weights, cancel, result classification | 009b-R04, R05, R06, R20 |
| `test_weights.py` | `If-None-Match`, sha256 and format checks, atomic write | 009b-R06 |
| `test_mqtt_adapter.py` | one adapter for paho 1.6.1 and 2.1.0 (fake modules for both, plus the real library; fails, not skips, when paho is missing) | 009b-R05, R08, R10 |
| `test_paths.py` | one absolute `policy_path` | 009b-R02, R07 |
| `test_cloud_sync_node.py` | node glue: spooling, CHARGED gating, cancel, telemetry without the password, configure failures, restart | 009b-R01 to R06, R08, R09 |
| `test_cloud_sync_launch.py` | launch structure; skipped without `launch_ros` | 009b-R01, R07 |

Run: `scripts/test-docker.sh <jazzy|lyrical>`. A single file: not verified here.

## Specs and requirements

`specs/009b-cloud`.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| rclpy re-init in one domain | flaky | share the module context from `conftest.py` |
| paho missing | `test_mqtt_adapter.py` real-library tests fail on purpose | install `python3-paho-mqtt` |
