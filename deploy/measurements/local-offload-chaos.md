# Local offload run and detector kill test (009a-R15, R16)

Measured 2026-11-27 on ROS 2 **Jazzy** only, entirely on one machine: local k3d cluster `kuberostics`, no remote cloud.
The Lyrical image (`vacuum-detector:lyrical`) was **not** run through this test: until it is, the offload kill test has a gap
against Art. X (both distros). One run of 5 kills is an observation, not a statistical result.

## Verdict against 009a

- **009a-R15 is NOT met by this run.** Kill 4 took 2.52 s to OPEN against the 2.0 s bound (`open_threshold_s` 1.5 s + 0.5 s);
  `tools/chaos/analyze_offload_bag.py` would exit 1 for this run. Four of five kills were within the bound.
- **R15 "the orchestrator mode shall not change" is not verified**: there was no mode publisher in the run, so no mode data was
  recorded and the analysis reports `UNVERIFIED` (the tool now exits 3 in that case instead of passing it).
- R16 (stamp monotonicity): 0 violations in 590 detections on the output topic.
The raw rosbag, `kills.csv` and the logs stay in `tools/chaos/local-logs/` (gitignored); this file holds the derived numbers.

## Setup

- Cloud: Pod `detector` (`detector_cloud` + `zenoh-bridge-ros2dds` sidecar) rendered from `deploy/k8s/detector.yaml.tpl`
  (`scripts/render-detector-local.sh`), image `vacuum-detector:jazzy`, **yolo11n** weights, CPU only, NodePort 30448.
- Robot: one container (`tools/chaos/local_robot.sh`, 2 CPUs) with a synthetic camera (one JPEG, `rgb8`, 2 Hz), `image_throttle`,
  `detector_local` (yolo11n, hot standby) and `detection_selector`; the bridge sidecar shares its network namespace.
  The projector was **not** in the run: its `activate` transition hangs (see below).
- Transport: `zenoh-bridge-ros2dds` (assumption for Q-06, not confirmed by the owner). A local run is LAN-like, so the impaired-link
  penalty of `robot-cloud-transport-benchmark.md` is not exercised.
- `tools/chaos/kill_detector.sh --kills 5 --settle 40 --robot-container chaos-robot`; analysis by `tools/chaos/analyze_offload_bag.py`.

## Result (5 kills, `report.md`)

| kill | to OPEN (s) | within R15 bound (2.0 s) | to CLOSED (s) | CLOSED after Pod ready (s, approximate) | local frames forwarded | dropped inactive | dropped stale |
|---|---|---|---|---|---|---|---|
| 1 | 1.66 | yes | 34.16 | 2.48 | 66 | 7 | 0 |
| 2 | 1.47 | yes | 34.93 | 2.95 | 67 | 10 | 0 |
| 3 | 1.47 | yes | 34.97 | 3.01 | 67 | 8 | 0 |
| 4 | 2.52 | **no** | 35.50 | 2.49 | 68 | 11 | 0 |
| 5 | 1.48 | yes | 34.39 | 2.40 | 67 | 9 | 0 |

- Time to detect the failure and fall back to local = time to OPEN: 1.47 to 2.52 s (median 1.48 s; `open_threshold_s` is 1.5 s). The
  selector forwards local detections from the OPEN transition on. Kill 4 exceeded the R15 bound by 0.5 s (one outlier in five).
- Pod restart (kill to rollout complete): 31.7 to 33.0 s (image already on the node; the model loads in about 2 s, the rest is Pod
  scheduling, the weights init container check and the lifecycle script). **This run had no readinessProbe**, so "Pod ready" meant
  only that the containers had started, before `configure`/`activate` finished. The column "CLOSED after Pod ready" (2.4 to 3.0 s,
  against `stable_window_s` 3.0 s) is therefore approximate. The manifest now has a readinessProbe (marker file written by
  `run-cloud.sh` after activate); it has not been re-measured.
- Time to recover (kill to CLOSED): 34.2 to 35.5 s.
- Output stream during the outage: no stale or watermark drops (`dropped_stale` 0, `dropped_watermark` 0), but frames were lost
  at the selector: the cloud answers stop at the kill, and the breaker needs `open_threshold_s` (1.5 s, about 3 frames at 2 Hz;
  2.52 s in kill 4) to open, so about 3 frames (5 in kill 4) have no detection. `dropped_inactive` counted 7 to 11 per kill
  (table). Detections on the output topic over the run: 590.

## Findings

- Ad-hoc observations (not repeated, not part of the 5-kill result): yolo11x on CPU takes about 1.0 to 1.4 s per frame in the Pod (4 CPU limit): at 2 Hz the queue saturates, `last_cloud_age_s` reached
  3.9 s and the breaker never closed. The measured run therefore uses yolo11n in the cloud. yolo11x needs a GPU or a lower image rate.
- Ad-hoc observation: yolo11n on the robot container (2 CPUs) takes about 0.3 to 0.4 s per frame; at 4 Hz the local standby falls behind and every local
  response is stale (`dropped_stale` grew about 6 per second). The camera of the run is 2 Hz.
- The bridge does not discover a DDS node that starts after it with the default SPDP interval (30 s): no route is created. The Pod needs
  `CYCLONEDDS_URI` with `SPDPInterval` 1 s on the bridge (added to the manifest); the robot-side bridge is started after the nodes.
- Fixed in this change: the manifest passed `model:` instead of `weights`, `input_type`, `input_topic` and `output_topic`; nothing
  activated the lifecycle node (`docker/detector/run-cloud.sh` now does); the image did not put the venv (ultralytics) on the
  `PYTHONPATH` of the ROS console scripts; the container had no `workingDir` on a read-only root.
- Not fixed (source of `src/vacuum_*`, for the owner): `projector` hangs on `activate` (lifecycle services stop answering; reproduced
  alone, without traffic); `detector`, `detection_selector`, `image_throttle` and `projector` have no autostart.
