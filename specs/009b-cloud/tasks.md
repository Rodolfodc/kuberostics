# 009b: Tasks

`[P]` = can start in parallel with the other `[P]` tasks of the same tier. Each task cites its requirements; a task is
done only when the test or report that verifies them exists and passes. **Priority: lowest** (owner, 2026-11-29): start
these only when an agent is free of core-node and 009a work. Not cut (owner decision), but Art. IX.3 still applies if
the deadline is at risk.

**Pre-conditions (architect).** Contract changes of this spec are in the same commit as the spec (done). The
`escape_server` parameter `policy_path` comes with the spec 008 contract batch; until then R07's shared path is checked
with `PolicyInference.load` directly.

## Tier A: independent, can all start on 2026-11-30

- [ ] **T930** [P] `vacuum_cloud_sync` pure cores: `payload.py`, `spool.py`, `sync_gate.py`, `weights.py`, `sync_job.py`
  and their pytest tests (fixed StuckEvent fields incl. `inf`/NaN ranges validated against
  `stuck_event.v1.schema.json`; spool bound and atomic ack; gate edge and period; 304, 200, sha mismatch, bad format,
  timeout, rename order; attempt sequence with a failing publisher). No ROS imports. Owner: ros-dev. Depends on: none.
  (009b-R02 to R06, R20)
- [ ] **T932** [P] Cloud storage and wiring: `deploy/k8s/cloud-cycle.yaml.tpl` with DynamoDB Local (PVC), the bucket init
  Job (buckets, versioning on `policies`, anonymous read of `policies/approved/` only), Mosquitto ACL, NodePorts;
  Terraform resources behind `enable_cloud_sync`; `scripts/check-cloud.sh` policy checks for R17; images added to
  `IMAGES_ALL`. Owner: devops. Depends on: none. (009b-R17, R18)
- [ ] **T933** [P] Ingestion service `deploy/cloud/ingestion/` (pure `ingest_core` + paho/boto3 wiring, Dockerfile, tests
  with fake store/index: valid, duplicate, invalid). Owner: devops. Depends on: none (schemas are committed). (009b-R11)
- [ ] **T934** [P] Trap generator `deploy/cloud/trap_generator/` (pure `event_to_trap`, `split.is_heldout`, Job entry
  point, tests: output valid against `trap.v1.schema.json`, skip rules, idempotence, split vectors). Owner: devops.
  Depends on: none. (009b-R12, R13)

## Tier B: needs a Tier A task

- [ ] **T931** `cloud_sync` LifecycleNode, `mqtt_adapter.py`, `cloud_sync.launch.py` (`with_manager`), `skeleton.launch.py`
  argument `cloud`, telemetry and notifications; node tests with fake MQTT and HTTP (incl. slow network and deactivate
  during an attempt) and one `launch_testing` test (comes up active with `mqtt_host` empty; core unaffected when it
  fails configure); paho adapter test on both images. Owner: ros-dev. Depends on: T930. (009b-R01, R04, R07 to R10, R20)
- [ ] **T935** Approval dashboard `deploy/cloud/approval/` (pure copy/guard logic + stdlib HTTP page, basic auth from a
  Secret, tests with a fake store: pass/fail guard, copy keys, approvals item). Manifest in `cloud-cycle.yaml.tpl`.
  Owner: devops. Depends on: T932. (009b-R16)
- [ ] **T936** Job templates `deploy/k8s/training-job.yaml.tpl` and `twin-job.yaml.tpl` (image, command, CPU limit, MinIO
  credentials from the Secret, `restartPolicy: Never`, `backoffLimit: 0`). Owner: devops. Depends on: T932. (009b-R14, R15)

## Tier C: integration

- [~] **T937** Partial. End-to-end on the local k3d cluster, Jazzy and (if time) Lyrical robot container: the scenario of 009b-R19 with the committed synthetic weights as candidate; first checks the MinIO 304
  behaviour and the anonymous prefix (fallback in the plan). Result in `deploy/measurements/cloud-cycle-e2e.md`
  (outcomes and counts only, raw logs stay local). Owner: devops (robot launch by ros-dev on request). Depends on:
  T931, T932, T933, T934, T935. (009b-R19, 009b-R11b)
  **Status (2026-12-03).** There is no `scripts/cloud-cycle-e2e.sh`; the driver that exists is `rl/scripts/cloud_cycle_robot.py` (PR #104, test `rl/tests/test_cloud_cycle_robot.py`), which runs the real `vacuum_cloud_sync` classes (spool, `SyncGate`, `run_attempt`, `WeightsFetcher`) at library level against the live broker and weights store. The live rehearsal itself is outside the repository (`demo/`); `deploy/measurements/cloud-cycle-e2e.md` is not tracked here.
  | Item | State |
  |---|---|
  | Library-level run against the k3d cluster (spool, gate on CHARGED, publish, ingestion, approval, download, load) | done in the rehearsal (outside the repo) |
  | Broker restart (scale to 0 and back) loses no acknowledged event | found in the rehearsal, fixed by PR #115 (PVC `mosquitto-data`), 009b-R11b |
  | Approval of the candidate | by the override path with a reason: no candidate passed 008-R23 strictly |
  | ROS `cloud_sync` node (lifecycle, `lifecycle_manager_optional`) in the loop | not done (library level only) |
  | Docking (the real CHARGED transition) in the loop | not done (the gate was fed modes by the script) |
  | Lyrical robot container | not done |
  | Ungraceful broker crash | not tested (R11b limit) |
  | Report tracked in `deploy/measurements/` | not done |

## Owner does personally (rl-trainer tasks; agents do not start them)

- [ ] **T938** `rl/envs/traps.py`: trap v1 -> `EscapeEnv2D` scenario, `trap_fraction`, the R13 split with the same
  vectors as T934. **Owner does personally.** Depends on: spec 008 T804/T805, T934 (vectors). (009b-R12, R13)
- [ ] **T939** `rl/scripts/train_job.py`: train on train traps, export (008 T810), upload the candidate. **Owner does
  personally.** Depends on: T938, T936, spec 008 T809/T810. (009b-R14)
- [ ] **T940** `rl/scripts/twin_job.py`: 008 evaluation on held-out traps, `eval.json` with `pass`. **Owner does
  personally.** Depends on: T938, T936, spec 008 T811. (009b-R15)

## Schedule (suggested)

| Date | ros-dev | devops | owner |
|---|---|---|---|
| 2026-11-30 | T930 | T932, T933, T934 (three [P]) | - |
| 2026-12-01 | T931 | T935, T936 | 008 go/no-go |
| 2026-12-02 | T931 (both distros) | T937 | T938 if 008 passes |
| 2026-12-03 | fixes from T937 | T937 report | T939, T940 (optional) |
| 2026-12-04 | freeze | freeze | freeze |

If spec 008 is cut on 2026-12-01, T938 to T940 are dropped and T937 with the synthetic candidate is the delivery.

## Traceability

| Requirement | Tasks |
|---|---|
| 009b-R01 | T931 |
| 009b-R02, R03, R05, R06 | T930 |
| 009b-R04 | T930 (gate), T931 (node) |
| 009b-R07, R08, R09, R10 | T931 |
| 009b-R11 | T933, T937 |
| 009b-R11b | T937 |
| 009b-R12, R13 | T934, T938 |
| 009b-R14 | T936, T939 |
| 009b-R15 | T936, T940 |
| 009b-R16 | T935, T937 |
| 009b-R17, R18 | T932 |
| 009b-R19 | T937 |
| 009b-R20 | T930, T931 |
