# deploy/: cloud and robot-to-cloud deployment inputs

Templates and services consumed by `infra/` (Terraform), `compose.yaml` and the scripts. Specs: 009a (offload), 009b (cloud
cycle). Nothing here was run while writing this file (not verified here).

| Path | What |
|---|---|
| `bridge/` | `zenoh-bridge-ros2dds` allow-lists (`robot.json5`, `bridge-cloud.json5`) and loopback DDS config; see its `README.md` (R19) |
| `k8s/` | manifest templates: `detector`, `cloud-sync` (Mosquitto, MinIO), `cloud-cycle` (DynamoDB Local, ingestion, trap CronJob), `training-job`, `twin-job` |
| `cloud/ingestion/` | MQTT-to-storage ingestion service (`ingest.py`, `ingest_core.py`, tests, Dockerfile) |
| `cloud/trap_generator/` | trap generator and train/test split (`traps_core.py`, `split.py`, tests) |
| `cloud/approval/` | approval dashboard (`approval_core.py`, `app.py`, `pages.py`, `web.py`, tests, Dockerfile) |
| `cloud/init/` | bucket init script, Mosquitto ACL, anonymous-read policy |
| `cloud/live_check.py` | live check used by `scripts/check-cloud-live.sh` |
| `transport-bench/` | benchmark image and manifest for rmw_zenoh vs the bridge (Q-06) |
| `measurements/` | recorded benchmark and chaos-run reports |

Tests: `scripts/test-cloud-services.sh`, `scripts/check-cloud.sh`. Usage details: `infra/README.md`.
