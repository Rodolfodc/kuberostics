# deploy/cloud/

The services of the cloud cycle (spec 009b). Each service keeps its decisions in a pure `*_core.py` module with injected
collaborators, plus a thin wiring file and a `Dockerfile`; unit tests sit next to the code and run without a broker, MinIO or
cluster. Stuck events arrive over MQTT, are stored and indexed, become traps, feed a training Job, and an approved candidate is
published for the robot to download.

## Resources

| Path | Kind | Purpose | How to run or where used |
|---|---|---|---|
| `ingestion/` | service | MQTT to MinIO and DynamoDB Local (R11), dedup by `event_id` | Deployment in `k8s/cloud-cycle.yaml.tpl`; image `vacuum-cloud-ingestion:local` |
| `trap_generator/` | job | stuck event to `trap.v1` scenario, train/held-out split (R12, R13) | CronJob `trap-generator` (suspended); run once with `tools/k3s.sh -n vacuum-cloud create job --from=cronjob/trap-generator ...` |
| `approval/` | service | approval dashboard (R16): human approval of a passing candidate, manual override | Deployment; reached by `port-forward` only |
| `init/` | data | `init-buckets.sh`, `mosquitto-acl.conf`, `policies-anonymous.json` | bucket init Job and `scripts/check-cloud-live.sh` |
| `live_check.py` | script | helper of `scripts/check-cloud-live.sh` (publish, verify, traps) | not run by hand |

## Subfolders

| Folder | Entry point | Core | Tests | README |
|---|---|---|---|---|
| `ingestion/` | `ingest.py` | `ingest_core.py` | `test_ingest_core.py` | [ingestion](ingestion/README.md) |
| `trap_generator/` | `traps.py` | `traps_core.py`, `split.py` | `test_traps_core.py` | [trap_generator](trap_generator/README.md) |
| `approval/` | `app.py`, `web.py`, `pages.py` | `approval_core.py` | `test_approval_core.py` | [approval](approval/README.md) |
| `init/` | `init-buckets.sh` | | | (files commented in place) |

## Related

| What | Where |
|---|---|
| Manifests that deploy these | [`../k8s`](../k8s/README.md), [`infra/README.md`](../../infra/README.md) |
| Tests | `scripts/test-cloud-services.sh` (each folder in its own pytest process: same module names inside) |
| Live check | `scripts/check-cloud-live.sh` (builds two images locally, private Docker network) |
| Robot side | [`src/vacuum_cloud_sync`](../../src/vacuum_cloud_sync/README.md) |
| Event and trap schemas | `specs/009b-cloud/spec.md`, `specs/000-system/contracts/schemas/` |

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| MQTT user vs `robot_id` | ACL lets a user publish only under `vacuum/<username>/` | name each robot's user like its `robot_id` |
| MQTT 3.1.1 publish to another robot's prefix | broker still sends PUBACK, drops the message | only MQTT 5 reports "Not authorized" |
| `trap_generator/split.py` | `rl/envs/split.py` is a verbatim copy | change both, check `split_vectors.json` |
| Approval dashboard | in-memory single-use tokens, per-process key | run one replica; a restart invalidates open forms |
| Anonymous read | only `policies/approved/*` | the approval step is the only writer there |
