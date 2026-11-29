# Detector kill test on ROS 2 Lyrical, local k3d (009a-R15, R16)

Measured 2026-11-29, one machine, local k3d cluster `kuberostics`, no remote cloud. Both sides run **Lyrical**
(`vacuum-detector:lyrical` for the Pod and for the robot container; the bridge is not a ROS graph). One run of 5 kills is an
observation, not a statistical result. Jazzy run of the previous day: `local-offload-chaos.md`.

## Setup

- Image: `docker/detector/Dockerfile` of this branch (`scripts/build-detector-local.sh --distro lyrical`), with
  `src/vacuum_interfaces` and `src/vacuum_detection` taken from `origin/fix/detection-lifecycle` @ `cc5fd327` (PR #68), because the
  `detector` and `projector` executables are not on the base branch (PR #73). Built and run locally only.
- Cloud: Pod `detector` (`detector_cloud` + bridge sidecar in router mode), manifest from `deploy/k8s/detector.yaml.tpl` with the
  `readinessProbe` (marker written after configure and activate), yolo11n, CPU, DDS on loopback only, domain 232.
- Robot: `tools/chaos/local_robot.sh start --distro lyrical` (synthetic camera 2 Hz, `image_throttle`, local detector yolo11n,
  `detection_selector`; bridge as a Zenoh **client**, domain 50, loopback-only DDS). No projector in this run (see the next note).
- Mode: `synthetic_camera.py` publishes the constant string `CLEANING` on `/myRobot/behaviour/mode` every 0.2 s. This is a
  **stand-in**: it shows that nothing in the offload chain changes the mode, not how the real `behaviour_server` behaves.
- `tools/chaos/kill_detector.sh --kills 5 --distro lyrical --settle 40 --robot-container chaos-robot`.
- `tools/chaos/check_dds_isolation.sh --distro lyrical`: all checks passed before the run (outsiders see neither graph, no cloud
  detection with the bridge stopped, client mode, only the two R19 routes).

## Result (`report.md`; bag and logs stay in the gitignored `tools/chaos/local-logs/`)

| kill | to OPEN (s) | within R15 bound 2.0 s | to CLOSED (s) | CLOSED after Pod ready (s) | mode changed | forwarded | dropped inactive | dropped stale |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.94 | yes | 34.37 | 2.84 | no | 66 | 8 | 0 |
| 2 | 1.39 | yes | 34.82 | 3.72 | no | 66 | 6 | 0 |
| 3 | 1.28 | yes | 34.77 | 2.88 | no | 65 | 6 | 0 |
| 4 | 1.38 | yes | 34.79 | 2.81 | no | 66 | 6 | 0 |
| 5 | 1.39 | yes | 34.85 | 2.86 | no | 65 | 7 | 0 |

- 009a-R15: all 5 kills OPEN within 2.0 s (0.94 to 1.39 s); mode column **verified** against 0.2 s samples of the stand-in
  publisher (no change in any kill window). R16: 0 stamp violations in 535 detections. Verdict of the tool: PASS.
- Pod restart (kill to rollout complete, with the readinessProbe): 31.1 to 32.0 s. After each replacement Pod the robot-side client
  bridge reconnected by itself (no restart of the bridge container).
- Not measured: projector chain (see `local-offload-chaos-projector.md`), impaired links, yolo11x, GPU, any remote cluster.

## Fixed while doing this

- `ros2 bag record` of Lyrical does not accept the topics as positional arguments; `kill_detector.sh` now uses `--topics`
  (first attempt on Lyrical recorded nothing).
- The images on the machine predated `run-cloud.sh`'s readiness marker; the Pod was never Ready until the image was rebuilt.
