# The cloud part, explained (specs 009a and 009b)

For the presenter. It covers two things that the robot does with a cluster: **perception offload** (spec 009a: a large
YOLO detector in a Pod, with the robot falling back to a local one) and the **cloud cycle** (spec 009b: stuck events go
up, an approved escape policy comes down). The training itself is explained in `docs/demo/rl-explained.md` (not merged
yet: it exists only on branch `docs/rl-demo-guide`). The cluster demo script lives outside the repository, in the
folder that contains it: `demo/demo-k8s.sh` and its cheat sheet `demo/DEMO-K8S.md` (not under version control).

How to read the evidence labels used below:

| Label | Meaning |
|---|---|
| unit-tested | a pytest in the repository covers it (CI-style, fakes for MQTT, HTTP and S3) |
| measured locally | a report under `deploy/measurements/` with numbers, one machine, local k3d, no remote cloud |
| rehearsal | observed live in the rehearsal of 2026-12-03, recorded in `demo/DEMO-K8S.md` outside the repository; not reproducible from the repo alone |
| not verified here | read from code or specs only; nobody ran it while writing this file |

## 1. The 30-second version

The robot cleans without the cloud (Art. VII). The cloud adds two optional things:

1. While cleaning, it sends one small JPEG per half second to a bigger detector and uses the answer **only while the
   answer is fresh**. When the cloud is silent or slow, the local detector takes over by itself. The robot never waits.
2. When it docks (mode `CHARGED`) it uploads the places where it got stuck. The cloud turns them into training traps,
   trains a candidate escape policy, evaluates it on traps it never trained on, and **a person approves** it. The robot
   downloads approved weights only while docked, and only checks them with a hash before using them.

Honest status in one line: both flows run on a local k3d cluster, the learned policy is below the scripted escape, and
nothing is deployed to a real cloud (see section 7).

## 2. Big picture

![Cloud big picture](../diagrams/render/cloud-overview.svg)

Source: `docs/diagrams/cloud-overview.mmd`. Solid arrows are what exists on `main`. Two caveats built into the picture:
the detector Pod is **configured** for `yolo11x` but every measurement used `yolo11n` (section 9), and the robot side of
the cycle (`cloud_sync` as a ROS node, a real docking) was not run end to end in the rehearsal.

## 3. Flow A: perception offload (spec 009a)

![Perception offload sequence](../diagrams/render/cloud-perception-offload-seq.svg)

Source: `docs/diagrams/cloud-perception-offload-seq.mmd`.

| Step | What happens | Code | Evidence |
|---|---|---|---|
| 1 | `image_throttle` takes `/camera`, JPEG-encodes (quality 80) at `image_rate_hz` 2.0 Hz, copies the header, publishes `/myRobot/perception/rgb_throttled/compressed`. Depth never leaves the robot (009a-R03) | `src/vacuum_detection/vacuum_detection/` throttle core and node | unit-tested |
| 2 | The robot-side `zenoh-bridge-ros2dds` (client) forwards only that one topic; the Pod-side bridge (router) lets only `/myRobot/perception/detections/cloud` come back (009a-R19) | `deploy/bridge/robot.json5`, `bridge-cloud.json5`, `compose.yaml` service `bridge` (profile `offload`) | allow-lists configured (the file comment says `scripts/check-cloud.sh` keeps the two in sync, not verified here); routes checked by `tools/chaos/check_dds_isolation.sh` before the Lyrical run |
| 3 | `detector_cloud` runs YOLO and publishes a `Detection2DArray` whose `header` is the photo header, an empty array if nothing is seen (009a-R02) | `detector` node, `docker/detector/`, `deploy/k8s/detector.yaml.tpl` | unit-tested (backend `null`); measured locally with yolo11n |
| 4 | `detector_local` (yolo11n) is always running as hot standby and publishes on `.../detections/local` (009a-R04) | same `detector` node, `offload:=false` runs only this | launch tests |
| 5 | `detection_selector` (`SelectorCore`) judges every response in a fixed order: breaker transition, source gate, age filter, watermark filter. Each response ends in exactly one counter | `selector_core.py` | unit-tested (009a-R05 to R10) |
| 6 | `projector` (always on the robot) asks TF for the pose **at the photo timestamp**, picks the depth frame nearest that stamp, and publishes `/detections_markers` for the unchanged 2025S2 semantic node (009a-R12, R13) | projector core and node | unit-tested; ran in the projector chaos run |

### The three filters (explain them in this order)

| Filter | Rule | Counter | Why |
|---|---|---|---|
| Source gate | While CLOSED only cloud answers pass; while OPEN or HALF_OPEN only local ones | `dropped_inactive` | one source at a time, no duplicates |
| Age | `age = robot clock now - header.stamp` must be at most `max_age_s` = 0.67 s | `dropped_stale` | a robot at 0.30 m/s moves 0.20 m in 0.67 s: older answers put objects in the wrong place (`max_age_s = position_tolerance_m / v_max_m_s`) |
| Watermark | the photo stamp must be strictly newer than the last forwarded one | `dropped_watermark` | duplicates and out-of-order answers never reach the map |

`forwarded + dropped_inactive + dropped_stale + dropped_watermark` equals the number of responses received.

### The circuit breaker

![Circuit breaker](../diagrams/render/cloud-breaker.svg)

Source: `docs/diagrams/cloud-breaker.mmd`. Defaults: `max_age_s` 0.67, `open_threshold_s` 1.5, `close_threshold_s` 0.5,
`stable_window_s` 3.0. The hysteresis (different thresholds to open and to close, plus a 3 s stability window) stops
flapping. The invariant `close_threshold_s < max_age_s <= open_threshold_s` is checked when the node is configured; a
bad combination fails `configure`. A timer (`tick_rate_hz` 10) lets silence open the breaker even with no response.
"Healthy" means age at most `max_age_s` (0.67 s), not the 0.5 s that closes it again.

Things to say out loud:

- Slow counts as dead: a cloud answering at 0.9 s is dropped as stale, so the breaker opens after 1.5 s and local takes
  over. The cloud is never trusted for a late answer.
- Images keep going up while OPEN (009a-R11): that is the probe that lets the breaker close again.
- Accepted cost: up to 1.5 s without detections right after the cloud dies (local answers are `dropped_inactive` while
  the breaker is still CLOSED).
- `/myRobot/perception/detections` has one publisher, the selector (`max_publishers: 1` in `topics.yaml`).

## 4. Flow B: the cloud cycle (spec 009b)

![Cloud cycle sequence](../diagrams/render/cloud-cycle-seq.svg)

Source: `docs/diagrams/cloud-cycle-seq.mmd`.

| Stage | What happens | Code | Evidence |
|---|---|---|---|
| Spool | every `StuckEvent` is appended to `stuck_spool.jsonl` in any mode (500 records max, oldest dropped, counted in `spool_dropped`) | `vacuum_cloud_sync/spool.py`, `payload.py` | unit-tested |
| Gate | `SyncGate`: one attempt when the mode enters `CHARGED`, then every `sync_period_s` (60 s) while it stays; never two at once; leaving `CHARGED` cancels the running attempt; outside `CHARGED` no network connection is opened | `sync_gate.py`, `sync_job.py` | unit-tested; rehearsal gate print `CLEANING=null CHARGED=start CLEANING=null` |
| Publish | each record is published as JSON on `vacuum/<robot_id>/stuck/v1`, MQTT QoS 1, and removed from the spool only after its PUBACK (acked in batches of 20 and at the end). A crash can therefore duplicate, never lose | `mqtt_adapter.py`, `sync_job.py` | unit-tested with a fake client |
| Ingest | `ingestion` subscribes with a persistent session (`clean_session` false, manual ack), validates against `stuck_event.v1.schema.json`, checks that the topic's robot id equals the payload's, writes `stuck-raw/<robot_id>/<event_id>.json` (invalid ones to `stuck-rejected/`), then a conditional put in DynamoDB `stuck_events` (duplicate `event_id` changes nothing) | `deploy/cloud/ingestion/ingest_core.py`, `ingest.py` | unit-tested; rehearsal: 40 spooled events became 40 stored objects |
| Traps | the trap generator turns each stored event into a trap (scan beams within 2.0 m become at most 200 small discs, laser offset of the robot profile applied) under `traps/stuck/`. It is a suspended CronJob run by hand with `create job --from=cronjob/trap-generator` | `deploy/cloud/trap_generator/traps_core.py`, `deploy/k8s/cloud-cycle.yaml.tpl` | unit-tested; rehearsal |
| Split | a fixed rule decides train or held-out: first hex digit of `sha256(trap_id)`, `0` to `c` train, `d` to `f` held out (about 19 %). Producer, training and twin agree without talking | `split.py` (`is_heldout`), copied into `rl/` with shared test vectors | unit-tested |
| Training | Kubernetes Job, one run per `run_id`, reads train traps only, runs PPO then an evolution strategy, uploads `candidates/<run_id>/` (weights, `.sha256`, `golden.json`, `train.json`). Never writes `approved/` | `rl/scripts/train_job.py`, `deploy/k8s/training-job.yaml.tpl`, `scripts/render-job.sh` | rehearsal: 9.7 to 16.9 min live, 4 CPUs (details of training: `rl-explained.md`) |
| Twin | Kubernetes Job: the 2D evaluation of spec 008 on held-out traps for the candidate and for the scripted escape, writes `eval.json` with the metrics, the weights sha256 and `"pass"` by rule 008-R23 | `rl/scripts/twin_job.py`, `verdict()` in `rl/escape_rl/cloud.py` | rehearsal (see section 8: no candidate passed strictly) |
| Approval | dashboard lists candidates; Approve only if `pass` is true and `eval.json` names exactly these weights; otherwise only an Override with a required reason. Approving copies the sidecar then the weights to `policies/approved/escape_policy.json` (new object, new ETag) and writes an `approvals` item | `deploy/cloud/approval/approval_core.py`, `web.py`, `app.py` | unit-tested; rehearsal |
| Download | on the next `CHARGED` attempt: `GET` with `If-None-Match: <stored ETag>`. `304` changes nothing. `200`: also fetch `<url>.sha256`, check hash and `format` = `vacuum-escape-policy/1`, write temp files, fsync, rename weights then sidecar, ETag file last | `vacuum_cloud_sync/weights.py` | unit-tested; rehearsal: first download, then `not_modified` (304) |
| Hand-off | the file at `policy_path` is all there is (D-32): no service, no topic. `escape_server` reads it only with `strategy:=policy`, only while the mode is `CHARGED` and no goal is running, and keeps old weights if a file is rejected | `escape_server_node.py` (`PolicyHolder`) | unit-tested; the live load on a robot was **not** run in the rehearsal |

Default `strategy` is `scripted`, so on a default launch no weights file is ever read. The checks along this path are in section 13.

## 5. Components

| Component | What it does | Where in the repo | Image | Authentication | If it is down |
|---|---|---|---|---|---|
| `cloud_sync` (robot) | spool, upload in `CHARGED`, download approved weights | `src/vacuum_cloud_sync/` | robot images `docker/jazzy`, `docker/lyrical` | MQTT user = its `robot_id` + password read from a file (never logged); weights fetched anonymously | optional node under `lifecycle_manager_optional`; core unaffected (009b-R01); events keep spooling |
| `detection_selector`, `image_throttle`, `projector`, `detector_local` (robot) | offload chain | `src/vacuum_detection/` | robot images | none (inside the robot graph) | optional chain; without the cloud the selector forwards local |
| zenoh bridge (robot side) | Zenoh client; allow-list: 1 topic out, 1 in | `deploy/bridge/robot.json5`, `compose.yaml` | `eclipse/zenoh-bridge-ros2dds:1.10.2` (pinned by digest) | no authentication configured in these files | not under `lifecycle_manager_core`; robot keeps cleaning on local detections |
| detector Pod (`detector_cloud` + bridge router sidecar) | YOLO inference | `deploy/k8s/detector.yaml.tpl`, `docker/detector/` | `vacuum-detector:<distro>`, about 5 GB, built locally, never on GitHub Actions | none on the Zenoh NodePort 30448 in these files | breaker opens after 1.5 s, local takes over; Pod restart took 31 to 33 s |
| Mosquitto | MQTT broker | `deploy/k8s/cloud-sync.yaml.tpl` | `eclipse-mosquitto:2.0.20` | `allow_anonymous false`, password file from a Secret; ACL `pattern write vacuum/%u/#` (robots publish only under their own prefix, no read rule), user `ingestion` may read `vacuum/+/stuck/v1` | robot publish fails, spool kept, one WARN `CLOUD_SYNC_FAILED` per `CHARGED` episode |
| `ingestion` | MQTT to MinIO and DynamoDB | `deploy/cloud/ingestion/` | `vacuum-cloud-ingestion:local` (built locally) | MQTT user `ingestion`; MinIO root credentials | messages wait in the persistent session (broker side), nothing is lost while the broker session survives |
| MinIO | object store: `stuck-raw`, `stuck-rejected`, `traps`, `policies` (versioning on) | `deploy/k8s/cloud-sync.yaml.tpl`, `deploy/cloud/init/` | frozen `bitnamilegacy/minio` build pinned by digest | root credentials from a Secret; anonymous `GetObject` on `policies/approved/*` only, every bucket otherwise private | no download, no ingestion; robot unaffected |
| DynamoDB Local | index (`stuck_events`) and audit (`approvals`) | `deploy/k8s/cloud-cycle.yaml.tpl` | `amazon/dynamodb-local:3.3.2`, data on a PVC | none checked (credentials are placeholders); ClusterIP only | ingestion cannot dedup; approval cannot record |
| Trap generator | events to traps | `deploy/cloud/trap_generator/` | `vacuum-cloud-trap-generator:local` | MinIO root credentials | no new traps; existing ones stay |
| Training Job | produces a candidate | `rl/scripts/train_job.py`, `deploy/k8s/training-job.yaml.tpl` | `vacuum-cloud-rl:local` (`rl/cloud.Dockerfile`) | MinIO root credentials | no new candidate; the approved policy stays |
| Twin Job | evaluates a candidate | `rl/scripts/twin_job.py`, `deploy/k8s/twin-job.yaml.tpl` | same `rl` image | MinIO root credentials | candidate has no `eval.json` and cannot be approved |
| Approval dashboard | human gate | `deploy/cloud/approval/` | `vacuum-cloud-approval:local` | human operator, HTTP basic auth from a Secret (constant-time compare); form tokens bound by HMAC; listens on loopback in the Pod, no Service, no Ingress, reached by `port-forward` | nothing new can be approved; the robot keeps the last approved file |

## 6. What runs where

| Place | What runs there | Notes |
|---|---|---|
| Robot container (Jazzy or Lyrical, `network_mode: host`) | `cloud_sync`, `detector_local`, `image_throttle`, `detection_selector`, `projector`, `escape_server`, and the rest of the stack | ROS 2 graph; optional nodes under `lifecycle_manager_optional` |
| Robot-side service outside ROS | zenoh bridge (`compose.yaml`, profile `offload`) | needs `BRIDGE_CLOUD_ENDPOINT=tcp/<k3d node IP>:30448` |
| Host | CoppeliaSim 4.10.0 (ZeroMQ, port 23000) | not part of the cloud; the cycle demo needs no simulator |
| k3d cluster `kuberostics`, namespace `vacuum-cloud` | detector Pod, Mosquitto, MinIO, DynamoDB Local, ingestion, approval, trap CronJob, training and twin Jobs, bucket init Job | Terraform in `infra/` (`enable_cloud_sync`), manifests `deploy/k8s/*.yaml.tpl`; wrapper `tools/k3s.sh` |
| Docker host only, never CI, never pushed | the detector image (about 5 GB) | `scripts/build-detector-local.sh`; loaded with `k3d image import`; `imagePullPolicy: Never` |
| NodePorts | MQTT 31883, MinIO S3 30900, Zenoh 30448 | the approval page is not exposed |
| Not deployed anywhere | AWS mapping (IoT Core, S3, DynamoDB, EKS, Bedrock), a remote cluster, TLS | a diagram only; Terraform `aws` module does not exist |

## 7. Failure and recovery

| Failure | What the robot does | What recovers it | Evidence |
|---|---|---|---|
| Whole network down | keeps cleaning (Art. VII); spools every stuck event; `cloud_sync` opens no connection outside `CHARGED`; detections come from `detector_local` | next `CHARGED` attempt (or next period of 60 s); when the cloud is back the spool drains | unit-tested (gate, spool, selector); rehearsal `offline` step: sync fails with `connect failed`, spool kept (10 records), policy file still there |
| Broker down at the dock | publish fails on connect (`connect_timeout_s` 5 s), spool untouched, weights step still runs, one WARN `CLOUD_SYNC_FAILED` per episode | restart of the broker, next attempt; rehearsal: `stuck-raw` grew by 10 after the broker came back | rehearsal |
| Broker restart and its sessions | the robot-side spool is unaffected. Broker-side session state: on `main` the Mosquitto `data` volume is an `emptyDir`, so sessions and queued messages are lost on a Pod restart. A PVC for it is PR #115, **not merged yet**; `tools/k3s.sh start/stop` is PR #114, **not merged yet** | after #115 plus a graceful stop, sessions survive | read from `cloud-sync.yaml.tpl` on `main`; PR content not verified here |
| Detector Pod deleted or silent | selector goes OPEN after 1.5 s, WARN `CLOUD_DETECTOR_DOWN`, local forwarded, mode unchanged | Deployment recreates the Pod (31 to 33 s), breaker goes HALF_OPEN then CLOSED after 3 s of fresh answers, INFO `CLOUD_DETECTOR_RECOVERED` | measured locally, table below |
| Detector slow (late answers) | answers older than 0.67 s are `dropped_stale`; no healthy answer for 1.5 s opens the breaker | answers back under 0.5 s for 3 s | unit-tested; ad-hoc: yolo11x on CPU took 1.0 to 1.4 s per frame and the breaker never closed |
| Duplicate or reordered answers | watermark drops them (`dropped_watermark`) | none needed | unit-tested; 0 stamp violations in 590, 535 and 534 detections |
| Bad weights file | robot writes nothing and keeps the stored ETag; `escape_server` keeps what it loaded | next approval | unit-tested (sha mismatch, bad format) |
| Approval dashboard restart | open forms become invalid (safe); used-token memory is forgotten | reopen the page | by code (`web.py`); not run |

Detector kill test, 5 kills per run, one run each, one machine, **yolo11n** in the Pod, never yolo11x:

| Run (report) | Time to OPEN (s) | R15 bound 2.0 s | Kill to CLOSED (s) | Pod restart (s) | Stamp violations |
|---|---|---|---|---|---|
| Jazzy, 2026-11-27 (`local-offload-chaos.md`) | 1.47 to 2.52 | **not met**: kill 4 took 2.52 s | 34.2 to 35.5 | 31.7 to 33.0 | 0 in 590 |
| Lyrical, 2026-11-29 (`local-offload-chaos-lyrical.md`) | 0.94 to 1.39 | met, 5 of 5 | 34.4 to 34.9 | 31.1 to 32.0 | 0 in 535 |
| Lyrical with projector (`local-offload-chaos-projector.md`) | 1.00 to 1.56 | met, 5 of 5 | 34.5 to 35.0 | 31.0 to 31.9 | 0 in 534 |

Caveats to state: in the Jazzy run the mode was not recorded (R15 "mode unchanged" unverified) and the Pod had no
readinessProbe; in the Lyrical runs the mode was a stand-in publisher, not the real `behaviour_server`. Recovery time is
dominated by the Pod restart, not by the selector. About 3 frames (5 in Jazzy kill 4) get no detection while the breaker is
still CLOSED. The runs are LAN-like: the lossy-link penalty was only measured by the transport benchmark (section 9).

## 8. What the rehearsal showed (outside the repo)

All of this is from `demo/DEMO-K8S.md`, rehearsal 2026-12-03 (32 cores, 4 CPUs for the training Job). None of it is
in a report under `deploy/measurements/` (the report named by 009b's definition of done, `cloud-cycle-e2e.md`, does not
exist on `main`), and every box in `specs/009b-cloud/tasks.md` is still unchecked although the code is there. Treat these
as **rehearsal, not verified here**.

| Step | Observed |
|---|---|
| Bring up | `terraform apply` of 22 resources, 5 Deployments Ready, bucket init Job complete: 1 min 40 s |
| Cycle | robot spools 40 stuck events, uploads only on `CHARGED`; ingestion stores 40 objects; trap Job; training Job; twin Job; `eval.json` with sha256. 9.7 min (reduced budget) to 16.9 min (4 generations) live; 8.3 min with a pre-baked candidate |
| Approval | 401 without credentials; a forged token is refused (409); a real approval (200); replaying the same POST is refused (409); sha256 of the approved weights equals the sidecar and the one in `eval.json`; anonymous read of `approved/` works (200) and of `candidates/` is refused (403) |
| Robot download | only while `CHARGED`; the first attempt gets the weights, the next gets `not_modified` (304). Before any approval `weights=failed HTTP 404` is expected |
| Offline | broker scaled to 0: sync fails, spool kept, policy file kept; broker back, next `CHARGED` drains it |
| Policy quality | **no candidate passed 008-R23 strictly** (all 5 failed by a small margin on `free_after_rate` or success rate; an earlier run passed once). Approvals therefore went through the **override path**. That is the gate working, and why the override exists |

Scope of the robot side in the rehearsal: the real `vacuum_cloud_sync` classes ran in a container against the live
broker and store. The ROS `cloud_sync` node and a real docking sequence were not run, and `escape_server` did not load
the downloaded file in this rehearsal. No simulator and no ROS stack were involved.

## 9. Security model and honest limits

| Control | What it gives | Where |
|---|---|---|
| MQTT: password per user, `allow_anonymous false` | only known clients connect | `cloud-sync.yaml.tpl` |
| MQTT ACL `pattern write vacuum/%u/#` | a robot can publish only under its own `robot_id`; robots cannot read. The robot user name must equal its `robot_id` | `deploy/cloud/init/mosquitto-acl.conf` |
| Ingestion cross-check | topic robot id must equal `robot_id` in the payload, else the message goes to `stuck-rejected/` | `ingest_core.py` |
| Buckets private except `policies/approved/*` | the robot downloads with the standard library, no signing | `policies-anonymous.json`, `init-buckets.sh` |
| Versioning on `policies` | old approved versions are kept | `init-buckets.sh` |
| Dashboard basic auth, loopback bind, port-forward only | no network exposure of the approval page | `cloud-cycle.yaml.tpl`, `app.py` |
| Single-use approval token, 15 min, HMAC over run id, weights sha256 and eval sha256 | the form cannot be replayed or pointed at other weights | `deploy/cloud/approval/web.py` |
| `eval.json` must name the exact weights sha256 | an evaluation cannot be attached to other weights | `approval_core.py` (`Candidate.mismatch`) |
| Robot checks sha256 sidecar and `format` before writing; atomic rename | no partial or corrupted weights file | `weights.py` |
| Pods: non-root, read-only root filesystem, dropped capabilities, resource limits, no service-account token | basic hardening | `deploy/k8s/*.tpl` |
| Bridge allow-lists: one topic each way | no motion topic can cross (Art. VI) | `deploy/bridge/*.json5` |

Limits, to say before being asked:

| Limit | Detail |
|---|---|
| Override record is public | `approved/escape_policy.json.override.json` (approver, reason, evaluation) is readable anonymously like the rest of `approved/`, because the robot needs anonymous read there |
| MinIO root credentials | ingestion, trap generator, Jobs and the dashboard all use the root credentials of this local cluster; a scoped account is future work |
| sha256 binds, it does not authenticate | it ties an evaluation to weights, but anyone who can write `candidates/` could write both the weights and an `eval.json` |
| Single replica | the dashboard key and used tokens live in one process, so more than one replica would break tokens. Mosquitto, MinIO, DynamoDB Local, ingestion are also single, no high availability |
| No TLS, password auth only | Q-07 (protocol versioning, TLS, per-robot certificates) is out of scope; the Zenoh NodePort has no authentication configured in the repository files |
| MQTT 3.1.1 hides denials | with MQTT 3.1.1 the broker still returns a PUBACK for a publish to another robot's prefix and silently drops the message; only MQTT 5 answers "Not authorized" (`infra/README.md`, checked live there) |
| Frozen MinIO images | `bitnamilegacy/*` builds are pinned and receive no security updates |
| Local cluster only | no remote apply was ever done; AWS is a diagram |
| One robot | `robot_id` is a parameter (default `robot1`); Q-23 |
| Transport (Q-06) | the bridge is the recommended and implemented choice; the repository disagrees on whether it is "decided" (see section 11) |
| Detector model | `yolo11x` is the configured default; no measurement used it successfully. Local CPU takes 1.0 to 1.4 s per frame, which does not meet the 0.67 s age limit; it needs a GPU or a lower rate |
| Learned policy | below the scripted escape in the rehearsal; default `strategy` stays `scripted` |

Transport benchmark (T902, Lyrical only, same host, 640x480 JPEG at 2 Hz, 607 replies per cell, round trip without
inference time; `deploy/measurements/robot-cloud-transport-benchmark.md`):

| Link | Transport | p50 (ms) | p99 (ms) |
|---|---|---|---|
| lan | `rmw_zenoh` | 4.05 | 4.67 |
| lan | bridge | 5.15 | 5.89 |
| wan (netem 20 ms +/- 5 ms, 1 % loss, uplink only) | `rmw_zenoh` | 150 | 366 to 408 |
| wan | bridge | 393 | 566 to 580 |

On a lossy link the bridge is slower; it was chosen for structure (allow-list by construction, one binary for both
distros, motion loop stays on DDS), not for latency. Risk: with the bridge's p95 near 0.51 s, closing the breaker after
an outage can fail about a third of the time (spec 009a, "What the bridge's lossy-link tail implies"). Wi-Fi and
inference-time measurements were never made.

## 10. Questions the professor may ask

| Question | Short answer | Where to point |
|---|---|---|
| What if the cloud dies in the middle of cleaning? | Robot keeps cleaning. Breaker opens after 1.5 s and local detections take over. Measured 0.94 to 1.56 s in the Lyrical runs | `deploy/measurements/local-offload-chaos-lyrical.md`, `selector_core.py` |
| Why not just always use the cloud detector? | Art. VII: the robot must clean without network. Also late answers are wrong answers: the robot has moved | `specs/009a-offload/spec.md` |
| Why 0.67 s? | `position_tolerance / v_max` = 0.20 m / 0.30 m/s | 009a spec, "Concepts used" |
| Why different thresholds to open and to close? | Hysteresis so a flaky link does not flap | `cloud-breaker.mmd`, `SelectorCore` |
| How do you avoid duplicate or old detections on the map? | Watermark on the photo stamp, age filter, TF and depth looked up at the photo stamp | `selector_core.py`, projector |
| Why does the projector run on the robot? | It needs TF and depth at the photo time, and depth never leaves the robot | 009a spec R03, R12 |
| What leaves the robot? | Compressed RGB at 2 Hz, and stuck-event JSON in `CHARGED`. The bridge allow-list lets one topic out | `deploy/bridge/robot.json5` |
| Does yolo11x really run? | It is the configured default. Every measurement used yolo11n; yolo11x on CPU took 1.0 to 1.4 s per frame and the breaker never closed | `local-offload-chaos.md` findings |
| Why upload only when docked? | Battery, bandwidth, and the robot is not moving; plus it never needs the network to clean | 009b-R04, `sync_gate.py` |
| Can events be lost? | Not by the robot: a record leaves the spool only after the PUBACK. At-least-once, duplicates dropped by `event_id`. The spool is capped at 500, oldest dropped and counted | `spool.py`, `ingest_core.py` |
| What if the same event arrives twice? | Conditional put in DynamoDB; the second one changes nothing | `ingest_core.py` |
| Can robot A write as robot B? | The ACL limits publishing to `vacuum/<username>/`; ingestion also rejects a topic/payload mismatch. With MQTT 3.1.1 the denial is silent | `mosquitto-acl.conf`, `infra/README.md` |
| Why a human approver? | A learned policy moves the robot. The twin gives a number, the person decides | 009b spec D-33, R16 |
| What does the twin evaluate on? | Held-out traps the training never read, by a fixed hash rule, the candidate against the scripted escape on the same seeds | `split.py`, `verdict()` in `rl/escape_rl/cloud.py` |
| What is 008-R23? | Policy success rate and `free_after` rate must not be below the scripted primary phase, and parity with the robot code must hold | `specs/008-rl-escape/spec.md` |
| Did a candidate pass? | Not strictly in the rehearsal; approvals used the logged override. The override record is public | section 8 |
| Isn't the override a hole? | It needs a typed reason, logs a WARN, writes a record and marks the DynamoDB item. It is an accountable human decision, not a bypass. The default strategy stays scripted | `approval_core.py` (`approve_override`) |
| Can someone swap the weights after approval? | The robot checks the sha256 sidecar. But the sidecar and weights are in the same bucket: anyone who can write `approved/` can write both. sha256 binds, it does not authenticate | section 9 |
| How does the robot know there are new weights? | `If-None-Match` with the stored ETag: `304` or `200` | `weights.py` |
| How does `escape_server` get them? | A file at `policy_path` (D-32). It reads it only in `CHARGED`, no goal running, only with `strategy:=policy` | `escape_server_node.py` |
| Is the learned policy used by default? | No, default is `scripted` | section 8, `docs/STATUS.md` |
| Is this on AWS? | No. Local k3d only. The AWS mapping is a diagram | `docs/architecture.md` section 4 |
| Why no TLS? | Out of scope (Q-07); local cluster, password auth | spec 009b "Out of scope" |
| Why is the approval page not exposed? | No Service, no Ingress, loopback bind; port-forward only | `cloud-cycle.yaml.tpl` |
| What if the broker restarts? | Robot spool is safe. Broker session persistence needs the PVC of PR #115 (not merged yet) | section 7 |
| Does it work on both ROS distros? | Detector chaos runs: Jazzy and Lyrical. `vacuum_cloud_sync` tests run on both in `scripts/test-docker.sh`; the paho 1.6.1 versus 2.1.0 difference is handled by library version | `mqtt_adapter.py`, `src/vacuum_cloud_sync/README.md` |
| Did you validate the robot side of the cycle with a real dock? | No. Library level only; the ROS node and a real docking were not run | section 8 |

## 11. Known inconsistencies in the repository (for the maintainers)

| Where | Statement | Reality on `main` |
|---|---|---|
| `docs/diagrams/f2-circuit-breaker.mmd` | "age at most 1.5 s" to open | `SelectorCore`: healthy is age at most `max_age_s` (0.67 s); use `cloud-breaker.mmd` |
| `docs/diagrams/f4-failure-and-recovery.mmd`, `a3-perception-offload.mmd` | "no readinessProbe" | `detector.yaml.tpl` has a readinessProbe (marker file after activate) |
| Q-06 | `deploy/bridge/README.md`, `compose.yaml`: decided. Spec 000, 009a, `infra/README.md`: awaiting the owner | undecided in the specs |
| `docs/STATUS.md`, `CLAUDE.md`, spec 009b plan | policy not wired into `escape_server` | `escape_server_node.py` has `strategy: policy` and `policy_path`; the skeleton passes them |
| `specs/009b-cloud/tasks.md` | all tasks unchecked | the code and templates exist |
| `infra/README.md` "Not built" | no Job run recorded in the repository | true for `deploy/measurements/`; runs exist only in the rehearsal |
| `deploy/measurements/cloud-cycle-e2e.md` | named in 009b definition of done | not on `main` |

## 12. Glossary

| Term | Meaning |
|---|---|
| Offload | running the heavy detector off the robot |
| Hot standby | the local detector is always running so the switch needs no startup |
| Circuit breaker | state machine (CLOSED, OPEN, HALF_OPEN) that stops using a failing dependency and probes it for recovery |
| Hysteresis | different thresholds to enter and leave a state, so it does not flap |
| Watermark | the newest photo stamp already forwarded; older or equal stamps are dropped |
| Age | robot clock now minus the photo `header.stamp` |
| Probe | images still sent to the cloud while the breaker is OPEN |
| `CHARGED` | orchestrator mode while docked and charging; the only time the robot touches the network for sync and loads new weights |
| Spool | local JSONL file of stuck events waiting for upload |
| PUBACK | MQTT QoS 1 acknowledgement; a record leaves the spool only after it |
| QoS 1 | MQTT delivery at least once |
| ETag, `If-None-Match` | object version tag; the conditional GET answers `304` when unchanged |
| Trap | a small 2D scene (discs around the robot) made from a real stuck event |
| Held-out | traps never used in training, by the sha256 rule; used only by the twin |
| Twin (digital twin) | here the 2D environment of spec 008 evaluating a candidate on held-out traps; not a CoppeliaSim twin |
| Candidate | weights under `policies/candidates/<run_id>/` not yet approved |
| `approved/` | the only anonymously readable prefix; what the robot downloads |
| 008-R23 | the pass rule: policy not below the scripted primary phase on success and `free_after`, plus parity |
| Override | approving a failing candidate with a required reason; leaves a public record |
| D-32 | weights reach `escape_server` only as a file |
| Art. VII | the cloud is optional; the robot cleans without network |
| k3d, K3s | local Kubernetes in Docker, cluster `kuberostics` |
| NodePort | Service type that exposes a port on the cluster node (31883, 30900, 30448) |
| Terraform `local` module | `infra/`, declares the cluster resources; `aws` module is not built |

## 13. How the data from the cloud is verified against the robot (and the reverse)

![Weights verification chain](../diagrams/render/cloud-weights-verification.png)

Source: `docs/diagrams/cloud-weights-verification.mmd`. Evidence label for the whole section: read from the code and its
pytest files; not run live by the author (not verified here), except what section 8 lists from the rehearsal.

**The one sentence to remember:** the robot does **not** rerun parity or performance. It checks format, integrity and
consistency of a file. Quality is judged by the twin Job and by the human.

### 13.1 Cloud to robot: four checks, in order

| # | Check | Who and where (open this) | What exactly is checked | If it fails |
|---|---|---|---|---|
| a | Twin Job: parity and performance | `rl/scripts/twin_job.py`: `evaluate_candidate`, `check_parity`; `rl/escape_rl/export.py`: `parity`; `rl/escape_rl/cloud.py`: `require_golden_rows`, `verdict`, constant `MIN_GOLDEN_ROWS` = 200 | `parity` reloads the weights with the robot's pure-numpy `PolicyInference` and compares its logits with `golden.json`, the logits the torch (SB3) network produced at export (`write_golden`): max error at most 1e-4 and the same argmax on every row that is not a near tie. `require_golden_rows` makes parity not ok with fewer than 200 rows. `verdict` then applies 008-R23 on the held-out traps: policy `success_rate` and `free_after_rate` not below `script_primary` on the same episodes, and parity ok. No `golden.json` gives parity `None`, reported as "parity was not checked", which fails | `eval.json` has `pass: false` with the reasons; a candidate whose weights the robot code would reject stops the Job (`_policy` raises `JobError`) |
| b | Approval dashboard: integrity and binding | `deploy/cloud/approval/approval_core.py`: `load_candidate`, `_check_pair`, `_check_eval`, `approve`, `approve_override`; `web.py`: `Dashboard.token`, `_checked` | `_check_pair` repeats the robot's own test: sha256 of the weights equals the sidecar, JSON object, `format` = `vacuum-escape-policy/1`. `_check_eval` needs a boolean `pass` and a well-formed `sha256`. `Candidate.mismatch`: `eval.json` must name exactly these weights. `approve` only when `pass` is true and no mismatch; otherwise `approve_override` with a non-empty reason (at most 500 characters), a WARN, and `approved/escape_policy.json.override.json`. The form token is single use, expires after 15 minutes and is an HMAC over run id, weights sha256 and eval sha256, so the form cannot be pointed at other content | refused with HTTP 409 and a message; nothing is copied. A candidate with no readable `eval.json` cannot be approved at all |
| c | Robot `cloud_sync`: transfer integrity | `src/vacuum_cloud_sync/vacuum_cloud_sync/weights.py`: `WeightsFetcher.fetch`, `_check`, `_write`, `_stored_etag` | conditional `GET` with `If-None-Match` (`304` changes nothing); on `200` also `GET <url>.sha256`; `_check`: sha256 of the body equals the first token of the sidecar, body is JSON, `format` = `vacuum-escape-policy/1`. `_write`: temporary files in the same directory, fsync, `os.replace` weights, then sidecar, then the ETag file last (without an ETag it deletes the old one, so a stale ETag can never answer `304` for different content). It never loads or interprets the weights | `rejected` or `failed`: nothing written, stored ETag kept, counted in telemetry (`weights_rejected`) |
| d | Robot `escape_server`: gate, parse, swap, run | `src/vacuum_coverage/vacuum_coverage/core/policy_loader.py`: `PolicyHolder.poll`; `core/escape_policy.py`: `LoadGate.decide`, `PolicyInference.load`, `_parse`, `_check_matrix`, `logits`; `core/policy_session.py`: `PolicyEscapeSession` | see 13.2 | keeps the weights already loaded; a policy error during a goal falls back to the scripted sweep |

### 13.2 Step d in detail (what the robot code itself enforces)

| Order | Rule | Function |
|---|---|---|
| 1 | no `policy_path`, or last mode is not `CHARGED`: skip | `PolicyHolder.poll`, `LoadGate.decide` |
| 2 | check is due only on entering `CHARGED` and then every `policy_check_period_s` | `PolicyHolder.on_mode`, `poll` |
| 3 | a goal is running: skip **without even hashing the file**; stays due and retries after the goal | `PolicyHolder.poll` |
| 4 | file missing or unreadable: reject (logged once) | `LoadGate.decide` (`reject`) |
| 5 | file sha256 equals the loaded one: skip ("weights unchanged") | `LoadGate.decide` |
| 6 | otherwise load into a **fresh** `PolicyInference` (the held one is never mutated) | `PolicyHolder.poll` with `factory` |
| 7 | sidecar `<path>.sha256` required (a missing one rejects), exactly 64 lowercase hex, must equal the file's sha256 | `PolicyInference.load` |
| 8 | valid JSON object, `format` = `vacuum-escape-policy/1`, `obs_version`, `n_obs`, `n_actions`, `action_table_version` equal to the robot's constants | `PolicyInference._parse` (`_REQUIRED_INT_FIELDS`) |
| 9 | `range_cap_m` positive, finite and equal to what the robot expects (`RANGE_CAP_M` = 2.0, passed as `expected_range_cap_m`); `n_sectors` = 30 | `_parse` |
| 10 | layers: each with `W`, `b`, `activation`; `W` 2-D, `b` 1-D, first layer takes 43 inputs (`N_OBS`), each layer's input width equals the previous output width, the last layer has 8 outputs (`N_ACTIONS`); every value finite (`_check_matrix`) | `_parse`, `_check_matrix` |
| 11 | swap only on success, under the lock, asking `goal_running()` **again** right before the swap; a goal that slipped in during the read discards the load and stays due | `PolicyHolder.poll` |
| 12 | on rejection: WARN, `rejects` counted, loaded weights kept; the same bad file is counted and logged once | `PolicyHolder._reject` |
| 13 | at run time `logits()` raises `PolicyError` for a wrong observation size or a non-finite output | `PolicyInference.logits` |
| 14 | any exception in the observation builder or the policy, a missing scan, or a used-up primary budget abandons the policy phase and starts the fallback sweep on the same step | `PolicyEscapeSession._auto_step`, `_abandon` |

The weights are read only with `strategy:=policy`; with the default `scripted` no file is read and no mode subscription
exists (`escape_server_node.py`). The speed limits still apply: `PolicyEscapeSession` clips every command to
`max_linear_speed_m_s` and `max_angular_speed_rad_s`, and `policy_config_problems` fails configure if the action table
exceeds them.

### 13.3 Robot to cloud: what is checked on the way up

| Where | Check | Function |
|---|---|---|
| Robot, before the spool | each record gets a fresh `uuid4` hex `event_id`; non-finite or non-positive scan ranges are written as JSON `null` (JSON has no `inf` or NaN); `robot_id` and `robot` must match their patterns; input the schema would reject raises `ValueError` | `vacuum_cloud_sync/payload.py`: `event_record`, `encode_ranges`, `valid_robot_id`, `valid_robot` |
| Robot spool | bounded to 500 records (oldest dropped and counted); a record leaves only after its PUBACK; a torn last line after a crash is skipped | `vacuum_cloud_sync/spool.py`: `Spool.append`, `ack`; `sync_job.run_attempt` |
| Broker | ACL: publish only under `vacuum/<username>/` | `deploy/cloud/init/mosquitto-acl.conf` |
| Ingestion | payload at most 256 KiB, UTF-8 JSON, valid against `stuck_event.v1.schema.json`, topic robot id equals payload `robot_id`; failures go to `stuck-rejected/<uuid>.json` with the errors; a duplicate `event_id` is counted as `duplicates` and changes nothing | `deploy/cloud/ingestion/ingest_core.py`: `handle`; `ingest.py` (`jsonschema.Draft202012Validator`) |
| Trap generator | skips and counts: `unknown_robot` (no laser offset), `no_scan_meta` (null angle metadata), `few_beams` (fewer than `MIN_BEAMS` = 5 usable beams after the radius and range filters), `invalid` (fails the trap schema); idempotent by `trap_id` | `deploy/cloud/trap_generator/traps_core.py`: `event_to_trap`, `run` |

### 13.4 Impact on the robot

| Situation | Effect on the robot |
|---|---|
| Weights truncated or corrupted in transfer | `WeightsFetcher._check` rejects (sha256 mismatch); nothing written; old file and ETag kept |
| Approved pair is fine but the sidecar is missing or not 64 hex | `cloud_sync` rejects it (sidecar HTTP status or mismatch); if a file reached `policy_path` anyway, `PolicyInference.load` rejects it |
| Weights are valid JSON but a different network shape (for example 42 inputs) | `_parse` rejects; loaded weights kept; WARN, `rejects` counted |
| `range_cap_m` differs from the robot's | `_parse` rejects ("the caller expects 2.0") |
| Weights contain NaN or Infinity | `_check_matrix` rejects at load; a non-finite output at run time raises in `logits` and the goal falls back to the sweep |
| New valid weights arrive while a goal is running | not read until the goal ends; a goal never sees the weights change under it |
| New weights arrive while cleaning (mode CLEANING) | not read; loaded only after the mode is `CHARGED` (Art. VII) |
| Valid, well-formed weights that behave badly | **not caught by the robot.** Only the twin Job (008-R23) and the human gate stand before this; at run time the budget and the fallback sweep bound the damage |
| Network or cloud down | no download; the last file stays in use; scripted escape if none |
| Event with all scan beams invalid | uploaded with `null` ranges, then skipped by the trap generator as `few_beams`; the robot is not affected |

### 13.5 Honest limit

The sha256 **binds** an evaluation to weights (`eval.json` names the weights it evaluated, the dashboard refuses a
mismatch) and detects corruption. It does **not authenticate** them: the sidecar travels beside the weights, so anyone
who can write to `candidates/` or `approved/` can write a consistent weights, sidecar and `eval.json`. Parity and
quality are also only as good as the 2D model (`eval.json` carries the limit text: "2D model not calibrated"). What
stands between a forged file and the robot is the access control of the bucket and the human approver, not a signature.
Signing the weights is not implemented.

## Related

- `docs/architecture.md` sections 3 to 9 (older diagrams; see section 11 above for the stale ones)
- `specs/009a-offload/spec.md`, `specs/009b-cloud/spec.md`, `specs/009b-cloud/plan.md`
- `src/vacuum_detection/README.md`, `src/vacuum_cloud_sync/README.md`, `deploy/README.md`, `infra/README.md`, `docker/README.md`
- `deploy/measurements/` (chaos and transport reports)
- `docs/demo/rl-explained.md`: the training itself (not merged yet, branch `docs/rl-demo-guide`)
- `docs/demo/DEMO.md`: the presenter script (not merged yet, branch `docs/install-run-demo-guides`)
- `demo/demo-k8s.sh`, `demo/DEMO-K8S.md`: cluster demo, outside the repository, next to it
