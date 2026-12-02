# 009b: Plan

## Shape of the solution

```
robot (ROS 2, Jazzy or Lyrical)                         local K3s (namespace vacuum-cloud)
-------------------------------                         ---------------------------------
stuck_detector --/myRobot/stuck--> cloud_sync           Mosquitto (exists) <--MQTT QoS 1-- cloud_sync (CHARGED only)
behaviour_server --mode--> cloud_sync                       |
/scan (metadata only) --> cloud_sync                    ingestion --> MinIO stuck-raw/  + DynamoDB Local stuck_events
cloud_sync: spool JSONL in <spool_dir>                       |
cloud_sync --GET If-None-Match--> MinIO policies/approved/escape_policy.json (anonymous read)
cloud_sync --atomic file drop--> <policy_path>{,.sha256,.etag}
escape_server (spec 008) --reads <policy_path> in CHARGED (008-R16)
                                                        trap generator Job --> MinIO traps/stuck/
                                                        (009c llm_agent  --> MinIO traps/llm/)
                                                        training Job (owner) --> policies/candidates/<run_id>/
                                                        twin Job (owner, 2D eval on held-out traps) --> eval.json
                                                        approval dashboard --> policies/approved/ + DynamoDB approvals
```

## Robot side: `src/vacuum_cloud_sync` (ament_python, ros-dev)

Follows D-18 to D-20: pure cores without ROS imports, a thin `LifecycleNode`, dependencies injected.

| Module | Content | Imports |
|---|---|---|
| `vacuum_cloud_sync/payload.py` | `event_record(stamp_s, cause, pose_xyzq, frame, scan_meta, ranges, robot_id, robot, uuid_fn)` -> dict (009b-R03); `encode_ranges` (non-finite and <= 0 to `None`) | stdlib, `math` |
| `vacuum_cloud_sync/spool.py` | `Spool(path, max_events, logger)`: `append`, `peek_all`, `ack(n)` (atomic rewrite), `dropped` | stdlib |
| `vacuum_cloud_sync/sync_gate.py` | `SyncGate(period_s)`: `on_mode(mode, now)` and `tick(now)` return `start` when an attempt is due (009b-R04); pure | stdlib |
| `vacuum_cloud_sync/weights.py` | `WeightsFetcher(http_get, fs, policy_path, timeout_s)`: the 304/200, sha256 and atomic-rename logic of 009b-R06; `http_get` injected (default `urllib.request`) | stdlib, `hashlib`, `json` |
| `vacuum_cloud_sync/mqtt_adapter.py` | `make_client(client_id)` (009b-R10 version check), `publish_all(client, topic, records, timeout_s)` -> number acknowledged | `paho.mqtt.client` (lazy import, so tests without paho still run the pure cores) |
| `vacuum_cloud_sync/sync_job.py` | `run_attempt(spool, publisher, fetcher, cancel_event)` -> result (`ok`, `partial`, `failed`), the sequence of R05 then R06 | stdlib |
| `vacuum_cloud_sync/cloud_sync_node.py` | `LifecycleNode`: subscriptions, telemetry, notifications, one worker `threading.Thread` per attempt with a cancel `Event` (R08) | `rclpy`, `vacuum_interfaces` |
| `launch/cloud_sync.launch.py` | arguments of `parameters.cloud_sync_launch`; `with_manager` (default true) starts a `lifecycle_manager_optional` with `node_names: [cloud_sync]`, as `detection.launch.py` does | launch |

`package.xml`: `exec_depend` `python3-paho-mqtt`, `rclpy`, `vacuum_interfaces`, `diagnostic_msgs`, `std_msgs`,
`sensor_msgs`, `lifecycle_msgs`; `test_depend` `python3-pytest`, `python3-jsonschema`. The schema files are read by the
tests from `specs/000-system/contracts/schemas/` (found by walking up from the test file, or `VACUUM_CONTRACT_DIR`), as
`vacuum_contract_tests` finds `topics.yaml`.

Manager name: `detection.launch.py` and `cloud_sync.launch.py` each start their own `lifecycle_manager_optional` with
`with_manager:=true`. Rule (009b-R01, same as the detection note in `topics.yaml`): a launch that runs both passes
`with_manager:=false` to both and runs **one** `lifecycle_manager_optional` with both node lists. `skeleton.launch.py`
gets `cloud:=false|true`; with `true` it includes `cloud_sync.launch.py` with `with_manager:=false` and starts its own
`lifecycle_manager_optional` with `node_names: [cloud_sync]` (autostart true without the sequencer; with
`with_sequencer:=true` the sequencer's `managers` list gains `lifecycle_manager_optional` and autostart is false).
`config/lifecycle_optional.yaml` keeps `node_names: []`; the launch overrides it.

Paths: `spool_dir` default `""` = `$ROS_HOME/vacuum/cloud_sync` or `~/.ros/vacuum/cloud_sync` (resolved by the node).
`policy_path`: the **node** default `""` means "no download" (009b-R06), because `escape_server`'s `""` means "no policy"
(spec 008) and the two must never disagree. The **launches** resolve their `policy_path` argument once to an absolute
path (empty = `$ROS_HOME/vacuum/escape_policy.json`, else `~/.ros/vacuum/escape_policy.json`) and pass the same string to
`cloud_sync` and, once spec 008 T812 adds the parameter, to `escape_server` (009b-R07). T812 is in PR #77, still open:
`escape_server` on `main` has no `policy_path` yet.

ROS domain: `vacuum_cloud_sync` tests use domain **232** (the spare of spec 000 §7, taken here).

## Cloud side (devops)

| Path | What |
|---|---|
| `deploy/cloud/ingestion/{ingest.py,ingest_core.py,Dockerfile,requirements.txt,test_ingest_core.py}` | 009b-R11. `ingest_core.handle(payload, store, index, validator)` pure; `ingest.py` wires paho 2.x (pip, pinned) and boto3 (S3 to MinIO, DynamoDB to DynamoDB Local, `endpoint_url`). |
| `deploy/cloud/trap_generator/{traps.py,traps_core.py,split.py,Dockerfile,test_traps_core.py}` | 009b-R12, R13. `event_to_trap(event, trap_radius_m, max_discs)` pure; `split.is_heldout(trap_id)` is the R13 rule, copied verbatim into `rl/` by the owner (or imported if `rl/` vendors it; one test on each side with the same vectors). |
| `deploy/cloud/approval/{app.py,approval_core.py,Dockerfile,test_approval_core.py}` | 009b-R16. Python standard library `http.server` + boto3; one HTML page, one POST. No framework. |
| `deploy/k8s/cloud-cycle.yaml.tpl` | DynamoDB Local, bucket init Job (`minio/mc`, pinned), ingestion, trap generator Job, approval, NodePorts. Rendered by Terraform and `scripts/check-cloud.sh` like the existing templates. |
| `deploy/k8s/training-job.yaml.tpl`, `deploy/k8s/twin-job.yaml.tpl` | Job templates with image and command as variables (009b-R14, R15). The owner fills the command. |
| `infra/modules/workloads` | new resources behind `enable_cloud_sync`; NodePorts proposed 31883 (MQTT) and 30900 (S3). If devops changes them, the `cloud_sync` defaults in `topics.yaml` stay `""` and only the launch example changes. |
| `scripts/cloud-cycle-e2e.sh` | 009b-R19 end to end on the local cluster (asks for confirmation for anything that changes cluster state, through `tools/k3s.sh` / `tools/tf.sh`). |

Images: the three service images share one `python:3.12-slim` base with pinned `paho-mqtt`, `boto3`, `jsonschema`
(versions chosen and pinned by devops; not verified here). Built locally and imported with `k3d image import`
(`imagePullPolicy: Never`), as the detector image. `scripts/setup_env.sh` `IMAGES_ALL` gains `amazon/dynamodb-local:3.3.2`
and the pinned `minio/mc` image (devops, same change).

## rl side (owner, personally)

| Path | What |
|---|---|
| `rl/envs/traps.py` | trap v1 -> scenario of `EscapeEnv2D` (discs and segments as obstacles; the robot placed at the origin, then pushed into contact along +x as the 008-R05 sampler does); `trap_fraction` in `env_v1.yaml` mixes traps with sampled scenarios |
| `rl/scripts/train_job.py`, `rl/scripts/twin_job.py` | entry points of the Jobs: download traps, run 008 training/export or evaluation, upload to `policies/candidates/<run_id>/` |

## Sequencing and risk

- Everything robot-side is testable with fakes on day 1; nothing waits for spec 008 (D-32 uses the synthetic weights).
- Highest risk: paho 1.6.1 vs 2.1.0 (R10). Mitigation: the adapter is the first thing T931 tests on both images.
- Second risk: MinIO anonymous prefix policy and 304 behaviour (R06, R17). Checked first in T937; fallback: a presigned
  URL generated by the approval service and stored as `weights_url` (no robot code change: it is still a plain GET).
- If time runs out: drop the dashboard UI and approve with a one-line `mc cp` documented in `infra/README.md` (keeps
  R16's copy semantics, loses the UI). Then drop the trap generator CronJob (run it by hand).
