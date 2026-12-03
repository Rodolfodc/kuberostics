# vacuum_cloud_sync

Robot-side cloud sync (spec 009b): spools every stuck event, and while the mode is CHARGED publishes the spool over MQTT and fetches the approved escape-policy weights.

## What it does

`cloud_sync` is an optional service node (D-09, Art. VII): it listens to `StuckEvent`, the mode and the scan,
and never publishes motion. Events are always written to a local JSONL spool. Only while `/myRobot/behaviour/mode`
is `CHARGED` does it run one attempt on a worker thread: publish the spool (MQTT QoS 1), then GET the weights file
to `policy_path`. It never loads the weights: `escape_server` re-reads that file (D-32). With an empty `mqtt_host`
sync is disabled, but the node stays active and keeps spooling. It runs on the robot, under
`lifecycle_manager_optional`, so its failure never touches the core managers.

## Layout

| Path | Role | Main classes/functions | Pure or glue |
|---|---|---|---|
| `vacuum_cloud_sync/` | the Python package, see its README | | |
| `launch/` | `cloud_sync.launch.py`, see its README | | |
| `test/` | pytest and launch structure tests, see its README | | |
| `package.xml` | deps: `rclpy`, `vacuum_interfaces`, `nav2_lifecycle_manager`, `python3-paho-mqtt`; test deps include `python3-jsonschema` | | build file |
| `setup.py`, `setup.cfg`, `resource/vacuum_cloud_sync` | ament_python install; console script `cloud_sync`; `resource/` is the ament index marker | | build files |

## ROS interface

Node `cloud_sync`: `LifecycleNode`. Contract: `specs/000-system/contracts/topics.yaml` (`cloud_sync` parameters, MQTT section).

| Name | Type | Direction | Purpose |
|---|---|---|---|
| `/myRobot/stuck` (`stuck_topic`) | `vacuum_interfaces/msg/StuckEvent` | subscribes | event to spool (ignored unless active) |
| `/myRobot/behaviour/mode` (`mode_topic`) | `std_msgs/msg/String`, reliable volatile depth 1 | subscribes | CHARGED gate |
| `/scan` (`scan_topic`) | `sensor_msgs/msg/LaserScan` | subscribes | only `angle_min`, `angle_increment`, `range_max` |
| `/myRobot/notifications` | `vacuum_interfaces/msg/Notification` | publishes | `POLICY_DOWNLOADED` (info), `CLOUD_SYNC_FAILED` (warn, once per CHARGED episode) |
| `/myRobot/telemetry/cloud_sync` | `diagnostic_msgs/msg/DiagnosticArray` | publishes | counters (spool size, sent, failures, weights) |
| MQTT `vacuum/<robot_id>/stuck/v1` | JSON, QoS 1 | publishes | one record per stuck event |
| HTTP GET `weights_url` (+ `.sha256`) | file | client | approved weights |

| Parameter | Default | Meaning |
|---|---|---|
| `robot_id` | `robot1` | `^[a-z0-9_-]{1,32}$` |
| `robot` | `myrobot` | robot profile name, `^[a-z0-9_]{1,32}$` |
| `stuck_topic`, `mode_topic`, `scan_topic` | `/myRobot/stuck`, `/myRobot/behaviour/mode`, `/scan` | inputs |
| `spool_dir` | empty | empty means `$ROS_HOME/vacuum/cloud_sync`, else `~/.ros/vacuum/cloud_sync` |
| `max_spool_events` | 500 | bound; the oldest are dropped |
| `mqtt_host` | empty | empty disables sync (spool only) |
| `mqtt_port`, `mqtt_username`, `mqtt_password_file` | 1883, empty, empty | broker; the password is read from a file, never logged |
| `sync_period_s` | 60.0 | further attempts while CHARGED |
| `connect_timeout_s`, `publish_timeout_s`, `http_timeout_s` | 5.0, 5.0, 10.0 | timeouts |
| `weights_url`, `policy_path` | empty | both needed for a download |
| `telemetry_rate_hz` | 1.0 | telemetry period |

## How it works

| From | Event | To |
|---|---|---|
| idle | mode enters CHARGED (`SyncGate.on_mode`) | attempt starts on a worker thread |
| attempt running | mode leaves CHARGED | attempt cancelled (no further network call) |
| CHARGED, idle | `sync_period_s` elapsed (`SyncGate.tick`, every 0.5 s) | next attempt |
| unconfigured | invalid parameter or unwritable `spool_dir` | `configure` fails (node not active) |

- Callbacks never block: the worker thread touches no ROS objects; the executor picks up the result (`_harvest`).
- Records leave the spool only after the PUBACK (acked in batches of 20 and at the end), so a crash gives duplicates, which the cloud drops by `event_id` (at-least-once).
- Weights are accepted only if the sha256 sidecar matches and the JSON `format` is `vacuum-escape-policy/1`; files are written atomically, ETag last.
- `on_deactivate` and `on_shutdown` cancel the worker and join it for `connect_timeout_s + 1`.

## Tests

See `test/README.md`. All of them run in `scripts/test-docker.sh <distro>`.

## Specs and requirements

`specs/009b-cloud` (009b-R01 to R10, R20); D-09, D-32; Art. VII.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| paho 1.6.1 (Jazzy image) vs 2.1.0 (Lyrical image) | different `Client` API | `mqtt_adapter.make_client` chooses by library version, not `ROS_DISTRO` |
| `RCLError` import | no public path on Jazzy | the node imports it from `rclpy._rclpy_pybind11` (works on both) |
| Empty `mqtt_host` or empty `policy_path` | no sync or no download, no error | set both in the params file for real use |
| Same node name `lifecycle_manager_optional` as detection | two managers clash | with another optional chain use `with_manager:=false` and one manager |
