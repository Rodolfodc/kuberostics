# 009a: Tasks

**Status baseline (2026-11-29):** the integration branch `main_local` at `14e05f7` (several PRs are merged there but still
open on GitHub). `[x]` = done there, `[ ]` with "Partial:" = some of it exists, `[ ]` alone = not started. Q-06 is still
awaiting the project owner; the cloud code assumes the bridge.

## Phase 0: preparation

- [x] **T901** (PR #21) Add `OffloadStatus` to `vacuum_interfaces`. (009a-R14)
- [x] **T902** [P] (done on Lyrical, same host; `deploy/measurements/robot-cloud-transport-benchmark.md`; `rmw_zenoh` better on the lossy link, p50 150 vs 393 ms, p99 366 vs 566 ms; Q-06 recommendation: bridge for structural reasons, with the `close_threshold_s` risk recorded in spec 000; awaiting the project owner) Measure the robot ↔ K3s transport with `rmw_zenoh` and with `zenoh-bridge-ros2dds`: latency and rate with a compressed RGB image at 2 Hz. Decide Q-06. (009a-R03)
- [x] **T903** [P] (PR #23, `specs/009a-offload/markers-format.md`) Read the 2025S2 semantic node and record the exact format of `/detections_markers` it expects. (009a-R13)

## Phase 1: tests first

- [x] **T904** (PR #11, includes the rulings of the plan) pytest tests of `selector_core`: age and watermark filters, every transition of the table and the hysteresis, with a simulated clock. (009a-R05 to R10)
- [x] **T905** [P] (PR #11) `projector` test with synthetic TF: transform at the photo timestamp, drop when there is no TF. (009a-R12)

## Phase 2: implementation

- [x] **T906** (`vacuum_detection/detector_node.py`, `detector_core.py`, `yolo_model.py`, `test_detector_node.py`, `test_detector_core.py`; backend `null` for graph tests without weights) `detector`: YOLO configurable by parameter, `header` copied, empty array when nothing is detected. (009a-R02, R04)
- [x] **T907** (PR #21) Node only; core done in T904/T905 (PR #11). `detection_selector` node, until T904 passes. Publish the status and the notifications. (009a-R05 to R11, R14)
- [x] **T908** (`vacuum_detection/projector_node.py`, `projector_pipeline.py`, `test_projector_node.py`, `test_projector_markers.py`; the `activate` hang seen in the local chaos run is fixed by commit `f74e7ef` (PR #68), but the chaos run was not repeated with the projector) Node only; core done in T904/T905 (PR #11). `projector` with depth cache by timestamp, until T905 passes. (009a-R12, R13)
- [x] **T909** (PR #21) `image_throttle`: compression and configurable rate. (009a-R03, R11)
- [ ] **T910** Partial: `docker/detector/Dockerfile` with `ARG ROS_DISTRO` exists; the image (about 5 GB) is built locally only, never by CI (`.github/workflows/cloud.yaml` validates Terraform and manifests), and only the Jazzy image was built and run (`vacuum-detector:jazzy`); the Lyrical image was not built. Detector Dockerfile with `ARG ROS_DISTRO`, built on the CI matrix. (009a-R17, R18)
- [ ] **T911** Partial: `infra/modules/workloads` (Deployment with `livenessProbe`, no `readinessProbe`, `transport` variable defaulting to the bridge with the R19 allow-list, `rmw_zenoh` refused without an override) passes `scripts/check-cloud.sh` offline; it was never applied to a remote cluster, and the local chaos run used the manifest rendered by `scripts/render-detector-local.sh`. Blocked on Q-06. Terraform (`infra/modules/workloads`) with Deployment, `livenessProbe` and the transport chosen in Q-06 (proposal: `zenoh-bridge-ros2dds` with the R19 allow-list; blocked on the owner's confirmation; depends on T902, T910; the bridge runs on the robot outside `lifecycle_manager_core`, cleaning continues if it dies, allow-list without `mux`/`cmd_vel`). (009a-R17, R19)
- [x] **T912** (`vacuum_detection/launch/detection.launch.py`, `test_launch_offload_false.py`, `test_launch_offload_true.py`, `test_launch_autostart.py`; also the arguments `autostart` and `with_projector`, PR #68) Launch with `offload:=true|false`. (009a-R01)

## Phase 3: verification

- [x] **T913** (`tools/chaos/kill_detector.sh`, `analyze_offload_bag.py`, `offload_analysis.py`, local harness `local_robot.sh`; result `deploy/measurements/local-offload-chaos.md`, Jazzy, local k3d, yolo11n: **009a-R15 NOT met** (kill 4 reached OPEN in 2.52 s against 2.0 s; the mode half not verified, no mode publisher), 009a-R16 met in that run) `tools/chaos/kill_detector.sh` and the rosbag analysis. Record the times and counters for the report. (009a-R15, R16)
- [ ] **T914** Partial: Jazzy only (T913); Lyrical not run (no Lyrical detector image). Run T913 on Jazzy and on Lyrical. (009a-R18)

## Phase 4: transport follow-ups (Q-06, from T902)

- [ ] **T919** Partial: `scripts/transport-bench.sh --distro jazzy` rewrites the image tag (commit `5bb6500`, whose message lists T919), but no Jazzy measurement was run or recorded. [devops] Repeat T902 with `scripts/transport-bench.sh --distro jazzy` (image `transport-bench:jazzy`; `rmw_zenoh` 0.2.x on Jazzy against the bridge 1.10.2), same 4 cells. Depends on T902 and T910 (distro images). (009a-R18, Q-06)
- [ ] **T920** Not started. [devops] Repeat T902 on the real robot-to-cluster link (Wi-Fi, not same host), both transports, with a real House-scene image, and record CPU of each transport. Depends on T902 and on a real image source (T909). If the bridge's age exceeds `close_threshold_s` in more than a small fraction of responses, reopen Q-06 in favour of `rmw_zenoh`. (009a-R03, R10, Q-06)
- [ ] **T921** Partial: no measurement; the local chaos run noted about 1.0 to 1.4 s per frame for yolo11x on CPU in the Pod (4 CPU limit) and 0.3 to 0.4 s for yolo11n on a 2-CPU robot container, as observations, not a benchmark. [devops] [P] Measure inference time of yolo11x in the K3s Pod (and yolo11n locally) so the real age (transport plus inference) can be compared with `close_threshold_s` and `max_age_s`. Depends on T906, T910. (009a-R05, R10)
- [ ] **T922** Not started. [devops] [ros-dev] Add to T913 one run with `tc netem` (20 ms +/- 5 ms, 1 % loss) on the uplink and report time to CLOSED and the share of `dropped_stale`. Depends on T907, T913. (009a-R16)
- [ ] **T923** Partial: `scripts/check_cloud_manifests.py` checks at deploy time that the bridge allow-lists hold exactly the two R19 topics of `topics.yaml`; it says itself that it is not the contract test of `vacuum_contract_tests`, and the allow-list was never negatively tested. [ros-dev] [P] Contract test of the R19 allow-list (only the two perception topics cross), generated from `contracts/topics.yaml`; depends on T911. (009a-R19, R03)
