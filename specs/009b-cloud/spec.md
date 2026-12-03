# 009b: Cloud cycle (dock sync over MQTT, retraining, approved weights)

Status: draft for review · 2026-11-29 · Depends on: 001 (`StuckEvent`, `lifecycle_manager_optional`, D-09), 005
(`stuck_detector`), 008 (weights format `vacuum-escape-policy/1`, `escape_server` load gate 008-R16), 009a (K3s, Terraform
`infra/`, Mosquitto and MinIO scaffold) · Used by: 009c (LLM agent writes traps into the same pool)

Innovation module. **Cut candidate (Art. IX.3, second in the cut order).** The project owner decided on 2026-11-29 not to
cut it, but it has the **lowest priority**: core nodes and the 009a offload come first. Everything here is the minimal
viable version (Art. IX.1), sized for 3 to 4 days of parallel agent work before the 2026-12-04 freeze.

## Goal

Close the loop of `docs/architecture.md` section 4 in its smallest form: the robot records every stuck event locally,
uploads the records over MQTT QoS 1 only while the orchestrator is in CHARGED, the cloud stores and indexes them, turns
them into training traps, a training Job produces a candidate escape policy, a 2D digital twin evaluates it on held-out
traps, a human approves it, and the robot downloads the approved weights with `If-None-Match` while CHARGED. The robot
never waits for the cloud and never needs it to clean (Art. VII).

## Out of scope

- Q-07 (protocol versioning beyond `schema` fields, TLS, per-robot certificates). Local cluster, password auth only.
- A CoppeliaSim digital twin. The robot with laser crashes headless and runs at about 2 to 4 steps/s in the GUI (D-11,
  D-29, `.sim/robot_report.txt`); the twin is the 2D evaluation of spec 008 on held-out traps (D-33). A CoppeliaSim
  twin is future work.
- The Terraform `aws` module. The mapping to AWS (IoT Core, S3, DynamoDB, EKS Jobs, Bedrock) stays a diagram; nothing
  here is deployed to AWS. The LLM agent (009c) has a Bedrock backend, which is the only AWS touch point.
- Training itself and the policy quality: spec 008, done personally by the project owner. This spec only defines how a
  training run is fed and how its output is published.
- Changing `StuckEvent.msg`, `Escape.action`, the mux, or any node of the motion loop.

## Decisions of this spec

| ID | Status | Decision | Rationale |
|---|---|---|---|
| D-32 | Proposed (architect default, 2026-11-29) | The robot hands new weights to `escape_server` **only through the file system**: `cloud_sync` writes `escape_policy.json` and its `.sha256` sidecar atomically at `policy_path`, the same path the launch passes to `escape_server` as `policy_path` (spec 008). There is no reload service or topic. | 008-R16 already makes `escape_server` re-check `policy_path` on entering CHARGED and every `policy_check_period_s`, reload only on a sha256 change, and keep the loaded weights when a file is rejected. A ROS interface would add a contract entry and a failure mode for nothing. It also means 009b does not wait for T812 or the 2026-12-01 go/no-go of spec 008: the hand-off is verified with the committed synthetic weights (`src/vacuum_coverage/test/data/synthetic_policy.json`). |
| D-33 | Proposed | The digital twin is the 2D environment of spec 008 (`rl/`, `evaluate.py`) run as a Kubernetes Job on **held-out traps**. Its pass criterion is the 008-R23 rule applied to those traps. A candidate that does not pass cannot be approved. | D-11 and D-29: no laser robot runs headless in CoppeliaSim at a useful rate. The approval gate needs a number, not a demo. |
| D-34 | Proposed | Stuck events and traps cross the robot/cloud boundary as JSON validated by committed JSON Schemas (`specs/000-system/contracts/schemas/stuck_event.v1.schema.json`, `trap.v1.schema.json`). The trap generator (from stuck events) and the LLM agent (009c, from complaints) emit the **same** trap schema. | Contract first (Art. I) also for non-ROS interfaces; one validator for both producers; the LLM output is checked like any other input. |

## Facts this spec relies on (checked 2026-11-29)

| Fact | Value | Source |
|---|---|---|
| Existing cloud scaffold | Mosquitto `eclipse-mosquitto:2.0.20` (password file, `allow_anonymous false`) and MinIO `minio/minio:RELEASE.2025-04-22T22-12-26Z` (PVC `policy-weights`), behind `enable_cloud_sync` | `deploy/k8s/cloud-sync.yaml.tpl`, `infra/modules/workloads/variables.tf` |
| paho-mqtt on the robot images | rosdep key `python3-paho-mqtt` (Ubuntu `*`). Ubuntu 24.04 (Jazzy) ships **1.6.1**, Ubuntu 26.04 (Lyrical) ships **2.1.0**. 2.x requires a `callback_api_version` argument in `Client(...)`; 1.6.1 has no `CallbackAPIVersion`. | `ros/rosdistro` `rosdep/python.yaml`; Launchpad `python-paho-mqtt` published sources (noble 1.6.1-1, resolute 2.1.0-1) |
| `MQTTMessageInfo.wait_for_publish(timeout)` on 1.6.1 | **Not verified** here (the timeout argument is believed to exist since 1.6.0); T931 tests it on both images. | - |
| `jsonschema`, `boto3` | rosdep keys `python3-jsonschema`, `python3-boto3` exist; only cloud services and tests use them, the robot node does not import `boto3` | `rosdep/python.yaml` |
| DynamoDB Local image | `amazon/dynamodb-local`, newest tag `3.3.2` | Docker Hub tags API, 2026-11-29 |
| MinIO conditional GET | S3 `GetObject` with `If-None-Match` returns `304 Not Modified` when the ETag matches (S3 API semantics). **Not verified** against the pinned MinIO image; T937 checks it. | S3 API docs (not re-read here) |
| Weights format and checks | `vacuum-escape-policy/1`, sidecar `<file>.sha256`, `PolicyInference.load` rejects a sha mismatch; committed synthetic pair for tests | `src/vacuum_coverage/vacuum_coverage/core/escape_policy.py`, `test/data/synthetic_policy.json{,.sha256}` |
| `StuckEvent` | `stamp`, `cause` (NO_PROGRESS, BUMPER), `pose` (`geometry_msgs/Pose`, map frame), `scan_ranges` (float32[]) | `src/vacuum_interfaces/msg/StuckEvent.msg` |

## Usage scenarios

1. **Cleaning without network.** `cloud_sync` is active (or absent). Each `StuckEvent` is appended to the local spool.
   Nothing is sent while the mode is not CHARGED.
2. **Dock sync.** The robot docks, the mode becomes CHARGED. `cloud_sync` publishes the spooled events (QoS 1), removes
   each one after its PUBACK, then requests the approved weights with `If-None-Match`. A `304` changes nothing; a `200`
   writes the new pair atomically, and `escape_server` (008-R16) loads it within `policy_check_period_s`, still in CHARGED.
3. **Network down at the dock.** The connect or the GET times out. The spool is kept, a WARN `CLOUD_SYNC_FAILED` is
   emitted once for this CHARGED episode, and the next period (or the next docking) tries again.
4. **Cloud cycle.** Ingestion stores each event in MinIO and indexes it in DynamoDB Local (duplicates dropped by
   `event_id`). The trap generator turns new events into traps. The owner starts a training Job; it uploads a candidate.
   The twin Job evaluates it on held-out traps. The approver opens the dashboard and approves a passing candidate,
   which becomes the approved object with a new ETag.

## Requirements (EARS)

Robot side: package `vacuum_cloud_sync`, node `cloud_sync` (owner ros-dev). A **service** node (Art. III.4): it never
publishes motion.

| ID | Requirement | Verification |
|---|---|---|
| 009b-R01 | `cloud_sync` shall be a `LifecycleNode` managed by `lifecycle_manager_optional` (D-09, Art. VII.2). Its absence, a failed transition or a crash shall not change the state of `lifecycle_manager_core` or `lifecycle_manager_nav`, nor the orchestrator mode. | launch_testing (core active with `cloud_sync` missing or failing configure) |
| 009b-R02 | While active, when a `StuckEvent` arrives on `stuck_topic` (default `/myRobot/stuck`) in any mode, the node shall append one record to the JSONL spool file `<spool_dir>/stuck_spool.jsonl` and flush it. Where the spool already holds `max_spool_events` (default 500) records, it shall drop the oldest one and count it in `spool_dropped`. | unit (core) |
| 009b-R03 | Each spool record shall validate against `stuck_event.v1.schema.json`: a fresh uuid4 `event_id`, `robot_id` and `robot` from parameters, `stamp` in seconds, `cause`, `pose` as `frame`/`x`/`y`/`yaw` (yaw from the quaternion, D-17), and `scan` with `angle_min`, `angle_increment` and `range_max` of the last message received on `scan_topic` (default `/scan`; `null` when none was received) and `ranges` = `scan_ranges` with every non-finite value or value <= 0 written as `null`. | unit (core, validated with `jsonschema` in the test only) |
| 009b-R04 | When the last mode received on `mode_topic` (default `/myRobot/behaviour/mode`) changes to `CHARGED`, and then every `sync_period_s` (default 60 s) while it stays `CHARGED`, the node shall start **one** sync attempt, unless one is already running or `mqtt_host` is empty. When the mode leaves `CHARGED` during an attempt, the node shall set the attempt's cancel event (the mechanism of R08), and the attempt shall make no further network call. While the mode is not `CHARGED`, the node shall open no new network connection. | unit (gate, pure) + node (fake mode publisher) |
| 009b-R05 | A sync attempt shall publish the spooled records in spool order, each as the UTF-8 JSON payload on MQTT topic `vacuum/<robot_id>/stuck/v1` with QoS 1, and shall remove a record from the spool only after its PUBACK arrives within `publish_timeout_s` (default 5 s). On the first failure (connect timeout `connect_timeout_s`, default 5 s; no PUBACK; broker error) it shall stop publishing, keep the remaining records and go on to the weights step. The spool rewrite shall be atomic (write a temporary file in `spool_dir`, then rename). | unit (fake MQTT client) |
| 009b-R06 | After the publish step, when `weights_url` and `policy_path` are both not empty (an empty `policy_path` means "no download", so a file is never dropped where nobody reads it), the attempt shall send `GET weights_url` with header `If-None-Match: <stored ETag>` (no header when none is stored), timeout `http_timeout_s` (default 10 s), using the Python standard library only. On `304` it shall change nothing. On `200` it shall `GET <weights_url>.sha256`, check that the body's sha256 equals the sidecar's first token and that the JSON has `format` = `vacuum-escape-policy/1`, then write the body and the sidecar to temporary files in the directory of `policy_path`, fsync them, rename the weights file onto `policy_path` and then the sidecar onto `<policy_path>.sha256`, and store the response ETag in `<policy_path>.etag`. On any other status, a timeout or a failed check it shall write nothing and keep the stored ETag. | unit (fake HTTP) |
| 009b-R07 | The node shall never load weights itself and shall expose no service or topic to `escape_server` (D-32). Every launch that starts `cloud_sync` (`cloud_sync.launch.py`, `skeleton.launch.py`) shall resolve its `policy_path` argument once to an **absolute** path (an empty argument becomes `$ROS_HOME/vacuum/escape_policy.json`, else `~/.ros/vacuum/escape_policy.json`, expanded) and pass that same string to `cloud_sync.policy_path` and, when `escape_server` runs with `strategy: policy`, to `escape_server.policy_path` (008 contract need). | inspection + launch_testing |
| 009b-R08 | Network work shall run off the executor thread, so that a slow network never delays a ROS callback by more than 50 ms. On deactivate or shutdown the node shall abort a running attempt and return within `connect_timeout_s + 1` s, leaving the spool and `policy_path` consistent (each either old or new, never partial). | node test (fake slow network) |
| 009b-R09 | The node shall publish `/myRobot/telemetry/cloud_sync` (`DiagnosticArray`, D-20) at `telemetry_rate_hz` (default 1 Hz) with the keys `enabled` (`mqtt_host` non-empty), `mode`, `spool_size`, `spool_dropped`, `events_sent`, `sync_attempts`, `sync_failures`, `last_sync_result` (`ok`, `partial`, `failed`, `disabled`, `none`), `last_sync_age_s`, `weights_etag` (first 12 characters), `weights_downloads`, `weights_not_modified`, `weights_rejected`. It shall emit a WARN `Notification` `CLOUD_SYNC_FAILED` at most once per CHARGED episode, on the first failed attempt, and an INFO `POLICY_DOWNLOADED` on each new weights file. Passwords and credential file contents shall never be logged or published. | node |
| 009b-R10 | The MQTT client shall work with paho-mqtt 1.6.1 (Jazzy image) and 2.1.0 (Lyrical image) through one adapter: it passes `callback_api_version=CallbackAPIVersion.VERSION2` when the module has `CallbackAPIVersion`, and nothing otherwise, and uses no callback whose signature differs between the two. This is a library-version check, not a `ROS_DISTRO` check; justification for Art. X.4: the library version, not the distribution, decides the API, and a pip-installed paho on either image would break a `ROS_DISTRO` test. | unit on both distros (CI matrix) |

Cloud side (owner devops; images built locally, never on GitHub Actions; manifests under `deploy/`, Terraform in `infra/`).

| ID | Requirement | Verification |
|---|---|---|
| 009b-R11 | The ingestion service shall subscribe to `vacuum/+/stuck/v1` with QoS 1 and a persistent session (fixed client id, `clean_session` false). For each message it shall validate the payload against `stuck_event.v1.schema.json`; store a valid one at `stuck-raw/<robot_id>/<event_id>.json` in MinIO and put an index item in the DynamoDB Local table `stuck_events` (partition key `robot_id`, sort key `stamp_event` = `<stamp zero-padded>#<event_id>`) with a condition that the item does not exist; count a duplicate `event_id` as `duplicates` and change nothing; store an invalid payload at `stuck-rejected/<uuid>.json` with the validation error. | unit (fakes) + e2e (T937) |
| 009b-R11b | The broker shall keep persistent sessions and queued QoS 1 messages on a persistent volume (PVC `mosquitto-data`, PR #115), so that a broker pod restart does not discard a message the broker has acknowledged (PUBACK) and that ingestion has not yet consumed. **Limit, not covered:** an ungraceful broker crash (kill, node loss) was not tested; Mosquitto persists to disk only at `autosave_interval` (default 1800 s, not verified against the pinned image `eclipse-mosquitto:2.0.20`) and on a clean shutdown, so a crash can lose up to that interval; this requirement covers the graceful restart only. | e2e: scale the broker to 0 and back, publish N events, `stuck-raw` grows by N (run in the demo rehearsal outside the repository; no test in the repository checks it) + `scripts/check-cloud.sh` (manifest) |
| 009b-R12 | The trap generator shall turn each stored stuck event that has no trap yet into a trap valid against `trap.v1.schema.json`: `trap_id` = `stuck_<event_id>`, beams with a non-null range <= `trap_radius_m` (default 2.0) converted to points in the robot frame, shifted from the laser frame to the robot frame by the laser x offset of the event's `robot` profile (a table in the generator configuration: `myrobot` 0.0 m, `p3dx` 0.0776 m, from spec 011; an unknown `robot` is skipped and counted), downsampled to at most 200 discs of radius 0.02 m, `class_hint` `unknown`, `rear_unknown` true. An event with null scan metadata or fewer than 5 usable beams shall be skipped and counted. It shall write the trap to `traps/stuck/<trap_id>.json`. It runs as a Kubernetes Job (manual or CronJob) and is idempotent. | unit + e2e |
| 009b-R13 | The trap pool shall be split into train and held-out sets by the first hex digit of `sha256(trap_id)`: `0` to `c` train, `d` to `f` held out (about 19 %). Training shall never read a held-out trap. The rule is fixed so that the producer, the training Job and the twin agree without coordination. | unit (rl adapter and generator share the rule) |
| 009b-R14 | The training Job (Kubernetes `Job`, image built locally from `rl/`, CPU limit) shall read the train traps, run the spec 008 training and export, and upload `policies/candidates/<run_id>/escape_policy.json`, `.sha256` and `train.json` (git sha, config hash, trap counts). It shall also upload `golden.json` (008-R12) next to them, which the twin needs for the parity check. **Owner does this personally** (rl-trainer tasks); devops supplies only the manifest and the bucket. | inspection (owner) |
| 009b-R15 | The twin Job shall run the spec 008 evaluation on the held-out traps for the candidate and for `EscapeScript` and upload `policies/candidates/<run_id>/eval.json` with the 008-R20 metrics per strategy and `"pass": true/false` by the 008-R23 rule (D-33). | inspection (owner) |
| 009b-R16 | The approval dashboard shall list the candidates with their `eval.json` and allow approving only a candidate with `"pass": true`. Approving shall copy the candidate's weights and sidecar to `policies/approved/escape_policy.json` and `policies/approved/escape_policy.json.sha256` (new object, so a new ETag), and write an item in the DynamoDB Local table `approvals` (`run_id`, approver, time, sha256). It shall require HTTP basic auth from a Kubernetes Secret and be reachable only by port-forward (no Ingress). **Amendment (owner, 2026-11-30):** `"pass": true` stays the normal path. A candidate with `"pass": false` may be approved only by an explicit manual override: a separate confirmation with a required reason, never the default button, which logs a WARN, writes `policies/approved/escape_policy.json.override.json` (approver, time, reason, the eval numbers, `override: true`) and marks the `approvals` item. A candidate without a readable `eval.json` cannot be approved. A later normal approval removes the record. | unit (copy logic with a fake store) + e2e |
| 009b-R17 | The `policies` bucket shall allow anonymous **read** of the prefix `approved/` only (so the robot downloads with the standard library and no signing), and nothing else anonymously. Mosquitto shall keep `allow_anonymous false`; the robot user may publish only under `vacuum/<robot_id>/` (ACL). Credentials come from Secrets created out of band (as in `infra/README.md`). | `scripts/check-cloud.sh` policy checks + inspection |
| 009b-R18 | Terraform (`infra/`, behind `enable_cloud_sync`) shall declare DynamoDB Local (`amazon/dynamodb-local:3.3.2`, data on a PVC), the bucket init Job (buckets `stuck-raw`, `stuck-rejected`, `traps`, `policies`, versioning on `policies`), the ingestion Deployment, the trap generator Job, the approval Deployment, and NodePorts for Mosquitto and MinIO so that a robot container on the host network reaches them. Every container keeps the security settings of the existing scaffold (non-root, read-only root, dropped capabilities, limits). | `scripts/check-cloud.sh` + `terraform plan` |

Integration and distributions.

| ID | Requirement | Verification |
|---|---|---|
| 009b-R19 | Needs the local cluster: an end-to-end run shall show, with a fake mode publisher and the stub `stuck_detector` trigger service: 3 events spooled outside CHARGED and none sent; all 3 sent and indexed once after CHARGED; a re-sent duplicate dropped by ingestion; traps generated; a candidate (the committed synthetic weights with a hand-written passing `eval.json`) approved; the robot downloading it once (`200`) and getting `304` on the next attempt; `PolicyInference.load(policy_path)` accepting the file. | local script + report (T937) |
| 009b-R20 | `vacuum_cloud_sync` shall build and pass its tests on Jazzy and Lyrical (Art. X). Tests use fakes for MQTT and HTTP; no test in CI needs a broker, MinIO or the cluster. | CI matrix |

## Contract changes (applied in the same commit, Art. I)

- `topics.yaml`: topic `/myRobot/telemetry/cloud_sync` (`since: "009b"`); `cloud_sync` in `lifecycle_manager_optional`
  (only with `cloud:=true`); `parameters.cloud_sync`; `parameters.cloud_sync_launch`; `skeleton_launch.cloud`; new
  top-level block `cloud` (MQTT topics and object keys, not read by the contract tests).
- `interfaces.md`: section "Cloud interfaces (non-ROS)"; Notification codes `CLOUD_SYNC_FAILED`, `POLICY_DOWNLOADED`.
- `schemas/stuck_event.v1.schema.json`, `schemas/trap.v1.schema.json` (new).
- No new `.msg`, `.srv` or `.action`. The `escape_server` parameters `policy_path` and friends stay in the spec 008
  contract batch (not applied here).

## Definition of done

- 009b-R01 to R10 and R20 tested; `vacuum_cloud_sync` green on Jazzy and Lyrical.
- 009b-R11, R12, R16 unit tests green in Docker; R17, R18 pass `scripts/check-cloud.sh`.
- 009b-R19 run once locally and recorded in `deploy/measurements/cloud-cycle-e2e.md` (numbers and outcomes only).
- R14, R15: done when the owner runs them; if spec 008 is cut at its go/no-go, the cycle still counts as done with the
  synthetic candidate of R19 (the pipeline is what 009b delivers, not the policy).

## Open questions

- Q-23: robot identity. `robot_id` is a parameter (default `robot1`); one robot only for the course. Per-robot
  credentials and ACLs per `robot_id` are Q-07 territory.
- Q-24: should the robot also upload compressed snapshots of `/map` around the event (better traps than one scan)?
  Not in version 1: one scan is enough to make a trap, and the map is not stable across cycles (spec 000 §8).
