# infra: cloud side on the local K3s cluster

Terraform for the local k3d cluster `kuberostics`. Specs: 009a (offload, R17, R19) and the cloud cycle of `docs/architecture.md`
section 4. Run only through the wrappers: `tools/k3s.sh` (cluster) and `tools/tf.sh` (fixed to this directory and to the
project's own kubeconfig). `apply`, `destroy` and `delete` need the user's confirmation.

## Subfolders

| Folder | What | README |
|---|---|---|
| `modules/workloads/` | the only module: namespace `vacuum-cloud`, detector, optional cloud-cycle scaffold | [workloads](modules/workloads/README.md) |

## Layout

| Path | What |
|---|---|
| `main.tf`, `variables.tf` | root: `kubernetes` provider (no `config_path`: `tools/tf.sh` exports `KUBE_CONFIG_PATH` and `KUBE_CTX`) |
| `modules/workloads` | namespace `vacuum-cloud`, detector Deployment (`livenessProbe`, weights volume, ConfigMaps, transport Service), optional cloud-sync scaffold |
| `../deploy/k8s/*.yaml.tpl` | the manifests, as templates; Terraform and `scripts/check-cloud.sh` render the same files |
| `../deploy/bridge/*.json5` | `zenoh-bridge-ros2dds` allow-lists (R19): `robot.json5` and `bridge-cloud.json5` |
| `../docker/detector` | detector image, `ARG ROS_DISTRO` |

## Detector image: built locally, never on GitHub Actions

The image is about 5 GB (CPU torch, ultralytics, ROS). CI (`.github/workflows/cloud.yaml`) only validates Terraform and manifests.
Build it by hand, one distro at a time (Art. X), from the repository root:

```bash
docker build -f docker/detector/Dockerfile --build-arg ROS_DISTRO=jazzy  -t vacuum-detector:jazzy  .
docker build -f docker/detector/Dockerfile --build-arg ROS_DISTRO=lyrical -t vacuum-detector:lyrical .
```

## Transport (Q-06): an assumption

The project owner has **not** confirmed Q-06. `variable "transport"` is the switch:

- `bridge` (default): `zenoh-bridge-ros2dds` sidecar with the R19 allow-list (only `/myRobot/perception/rgb_throttled/compressed` in and
  `/myRobot/perception/detections/cloud` out). NodePort 30448. This is the recommendation of `deploy/measurements/robot-cloud-transport-benchmark.md`.
- `rmw_zenoh`: `rmw_zenohd` router in the Pod, NodePort 30447. It has **no ACL here**, so it does not meet R19. The module refuses it
  (precondition) unless `-var allow_unfiltered_rmw_zenoh=true`, which is for measurements only. Writing the ACL and re-examining Art. VI/X
  are part of the owner's decision.

The robot side of the bridge is `compose.yaml` (service `bridge`, profile `offload`): `BRIDGE_CLOUD_ENDPOINT=tcp/<k3d node IP>:30448`.

## Usage

```bash
scripts/check-cloud.sh                       # Docker only: fmt, validate, render, policy checks, kubeconform (no cluster)
tools/tf.sh init -backend=false && tools/tf.sh validate     # offline verbs, no cluster needed
tools/k3s.sh up                              # creates the local cluster (state change: asks for confirmation)
tools/k3s.sh stop | start                    # stop / start it without deleting images or data (`up` also starts a stopped cluster)
tools/k3s.sh import <image>...               # local image -> node (k3d image import, ctr fallback)
tools/k3s.sh has-image <ref> | pull-image <ref>   # check / pull an image ref (digest included) inside the node
docker build -f docker/detector/Dockerfile --build-arg ROS_DISTRO=jazzy -t vacuum-detector:jazzy .
# If `k3d image import` errors (seen with eclipse-mosquitto:2.0.20), pull inside the node instead:
#   docker exec k3d-kuberostics-server-0 crictl pull docker.io/library/eclipse-mosquitto:2.0.20
k3d image import -c kuberostics vacuum-detector:jazzy      # the Pod never pulls the image (imagePullPolicy: Never)
tools/tf.sh plan -var ros_distro=jazzy       # read-only against the cluster
tools/tf.sh apply -var ros_distro=jazzy      # ASKS for confirmation; never run it unattended
```

State (`*.tfstate*`), `.terraform/` and `.k3s/kubeconfig` stay local and are gitignored. `.terraform.lock.hcl` is committed
(`scripts/check-cloud.sh --update-lock` regenerates it).

## Weights and secrets (none in git, none in images)

- **YOLO weights**: never committed (`*.pt`, `*.onnx` are gitignored) and not in the image. The Pod mounts the PVC `detector-weights` at
  `/weights`. Set `-var weights_url=<https url>`: an init container downloads the file once when it is missing (the weights mount is read-only in the detector container, so `kubectl cp` into it does not work; a one-off helper Pod mounting the same PVC is the alternative). The URL must not carry credentials.
- **MQTT and the weights store** (`-var enable_cloud_sync=true`) read credentials from Secrets that you create out of band; the values
  never enter Terraform or git:

```bash
tools/k3s.sh -n vacuum-cloud create secret generic policy-store-credentials \
  --from-literal=root-user=<user> --from-literal=root-password=<generated password>
mosquitto_passwd -c -b passwd <user> <password>          # in a container: eclipse-mosquitto:2.0.20
tools/k3s.sh -n vacuum-cloud create secret generic mosquitto-passwd --from-file=passwd=./passwd
```

## Detector Pod assumptions (to confirm with the detector owner)

- Executable `ros2 run vacuum_detection detector` (the node is in `src/vacuum_detection`; started by `docker/detector/run-cloud.sh`), node name
  `detector_cloud`, parameter `model` (a weights path under `/weights`). `model` is not in `contracts/topics.yaml` yet; the owner of the contract should add it.
- `livenessProbe` is `docker/detector/liveness.sh`: the node is in the ROS graph. A heartbeat from the detector would be a better probe.
- The Pod also needs the YOLO weights (see above); without them `configure` fails and the Pod restarts. Not verified here: no Pod was started for this edit.

## Cloud cycle storage and ingestion (spec 009b, `enable_cloud_sync`)

Declared by `deploy/k8s/cloud-sync.yaml.tpl` (Mosquitto with ACL, MinIO) and `deploy/k8s/cloud-cycle.yaml.tpl` (DynamoDB Local on a PVC,
bucket init Job, ingestion Deployment, trap generator CronJob (suspended), NodePorts). Extra Secret and local images:

```bash
tools/k3s.sh -n vacuum-cloud create secret generic ingestion-credentials \
  --from-literal=mqtt-user=ingestion --from-literal=mqtt-password=<password in the mosquitto passwd file> \
  --from-literal=aws-access-key-id=local --from-literal=aws-secret-access-key=local     # the last two: DynamoDB Local ignores them
docker build -f deploy/cloud/ingestion/Dockerfile -t vacuum-cloud-ingestion:local .
docker build -f deploy/cloud/trap_generator/Dockerfile -t vacuum-cloud-trap-generator:local .
k3d image import -c kuberostics vacuum-cloud-ingestion:local vacuum-cloud-trap-generator:local
tools/k3s.sh -n vacuum-cloud create job --from=cronjob/trap-generator trap-generator-manual      # run the trap generator once
```

- The mosquitto passwd file needs the user `ingestion` and one user per robot **named like its `robot_id`**: the ACL
  (`deploy/cloud/init/mosquitto-acl.conf`) lets a user publish only under `vacuum/<username>/`. Verified live: with MQTT 3.1.1 the broker
  still returns a PUBACK for a publish to another robot's prefix (the message is dropped); only MQTT 5 returns "Not authorized".
- NodePorts: MQTT 31883, MinIO S3 30900 (`mqtt_node_port`, `s3_node_port`), reachable at `<k3d node IP>:<port>`.
- Anonymous read: only `policies/approved/*` (`deploy/cloud/init/policies-anonymous.json`); the approval step copies a candidate there.
- MinIO images: `minio/minio` and `minio/mc` are no longer pullable. The defaults are the frozen `bitnamilegacy` builds pinned by digest;
  they get no security updates. Replace by a self-built image before using this outside a local cluster.
- The ingestion service uses the MinIO root credentials of this local cluster (a scoped service account is future work).
- Tests: `scripts/test-cloud-services.sh` (unit, Docker), `scripts/check-cloud-live.sh` (plain Docker, no cluster).

## Approval dashboard (009b-R16)

Part of `enable_cloud_sync`. Before `apply`, create its Secret (keys `username`, `password`) and build and import its image:

```bash
printf 'Password: '; read -rs APPROVAL_PASS; echo
printf 'username=<user>\npassword=%s\n' "$APPROVAL_PASS" |
  tools/k3s.sh -n vacuum-cloud create secret generic approval-credentials --from-env-file=/dev/stdin
unset APPROVAL_PASS
docker build -f deploy/cloud/approval/Dockerfile -t vacuum-cloud-approval:local .
k3d image import -c kuberostics vacuum-cloud-approval:local
tools/k3s.sh -n vacuum-cloud port-forward deployment/approval 8080:8080      # http://127.0.0.1:8080
```

## Not built

The LLM agent and the `aws` module are not scaffolded. The training and twin Job templates exist (`scripts/render-job.sh`) and so do
their entry points `rl/scripts/train_job.py` and `rl/scripts/twin_job.py` and the image recipe `rl/cloud.Dockerfile` (spec 009b
T939, T940 are still unchecked in `tasks.md`; no Job run is recorded in the repository).

## Related

| What | Where |
|---|---|
| Services and templates deployed | [`deploy/`](../deploy/README.md), [`deploy/k8s`](../deploy/k8s/README.md) |
| Wrappers | `tools/k3s.sh`, `tools/tf.sh` ([tools](../tools/README.md)) |
| Offline validation | `scripts/check-cloud.sh` ([scripts](../scripts/README.md)) |
| Diagram | `docs/architecture.md` section 4 |
