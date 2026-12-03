# deploy/

Everything the cloud side and the robot-to-cloud link need that is not Terraform: the cloud-cycle services (ingestion, trap
generator, approval dashboard), the Kubernetes manifest templates, the Zenoh bridge configuration, the transport benchmark
and the recorded measurements. `infra/` (Terraform) and the scripts consume these files; the robot runs without any of it
(Art. VII). Specs: 009a (offload) and 009b (cloud cycle).

## Subfolders

| Folder | What | README |
|---|---|---|
| `cloud/` | services of the cloud cycle and their init files | [cloud](cloud/README.md) |
| `k8s/` | manifest templates rendered by Terraform and by scripts | [k8s](k8s/README.md) |
| `bridge/` | `zenoh-bridge-ros2dds` allow-lists and loopback DDS config (009a-R19) | [bridge](bridge/README.md) |
| `transport-bench/` | image and manifest of the rmw_zenoh vs bridge benchmark (Q-06) | [transport-bench](transport-bench/README.md) |
| `measurements/` | written results of benchmarks and chaos runs (raw logs are gitignored) | [measurements](measurements/README.md) |

## How the pieces are used

| Need | Command | Notes |
|---|---|---|
| Unit tests of the cloud services | `scripts/test-cloud-services.sh` | Docker, no cluster |
| Live check of storage and wiring | `scripts/check-cloud-live.sh` | plain Docker, no cluster |
| Validate manifests and Terraform | `scripts/check-cloud.sh` | offline |
| Render a training or twin Job | `scripts/render-job.sh training\|twin <run_id>` | submit asks for confirmation |
| Transport benchmark | `scripts/transport-bench.sh` | needs the local cluster |

Step-by-step cluster usage, secrets and local images: [`infra/README.md`](../infra/README.md).

## Related

| What | Where |
|---|---|
| Cloud cycle diagram | `docs/architecture.md` sections 4 and 9 |
| Specs | `specs/009a-offload`, `specs/009b-cloud` |
| Robot side of the cycle | [`src/vacuum_cloud_sync`](../src/vacuum_cloud_sync/README.md), [`src/vacuum_detection`](../src/vacuum_detection/README.md) |
| Jobs' code | [`rl/`](../rl/README.md) (`scripts/train_job.py`, `scripts/twin_job.py`) |

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Secrets | never in git, Terraform state or images | create them out of band as `infra/README.md` shows |
| Training and twin Jobs | start as soon as they exist | render one run at a time with `scripts/render-job.sh`, never through `apply` |
| Detector and service images | not pulled by Pods (`imagePullPolicy: Never`) | build locally and `k3d image import` |
| Nothing here was run while writing this README | commands come from script headers | not verified here |
