# tools/chaos/

Fault injection for the detector offload (spec 009a-R15, R16, R19): delete the cloud detector Pod while the robot side runs,
record the selector's state to a rosbag, and compute time to OPEN, time to CLOSED and the drop counters. Everything runs in
Docker against the local k3d cluster; no simulator.

## Resources

| File | Kind | Purpose | How to run |
|---|---|---|---|
| `local_robot.sh` | script | robot side in ONE container network namespace: synthetic camera, real `image_throttle`, local detector, `detection_selector`, projector, and the bridge sidecar to the Pod | `tools/chaos/local_robot.sh start\|stop\|status\|logs [--distro jazzy] [--local-model yolo11n.pt] [--with-projector]` |
| `kill_detector.sh` | script | delete the Pod N times, record `OffloadStatus`, detections, notifications and mode, then analyse | `tools/chaos/kill_detector.sh [--kills 5] [--distro jazzy] [--settle 40] [--out DIR] [--robot-container NAME] [--yes]` |
| `check_dds_isolation.sh` | script | verifies that only the bridge carries traffic between robot and cluster, and that the robot bridge is a Zenoh client | needs `local_robot.sh start` and the Pod Ready; changes nothing in the cluster |
| `synthetic_camera.py` | node | synthetic sensors for the run, no simulator | started by `local_robot.sh` |
| `analyze_offload_bag.py` | script | reads the bag and prints the R15/R16 report | called by `kill_detector.sh` |
| `offload_analysis.py` | pure logic | the analysis itself (no ROS imports) | imported by the script and the test |
| `test_offload_analysis.py` | tests | pure tests | `scripts/test-chaos-tools.sh` (Docker, no ROS) |

Step-by-step instructions, prerequisites, how to read the report and troubleshooting: [MANUAL.md](MANUAL.md).

## Related

| What | Where |
|---|---|
| Results | [`deploy/measurements`](../../deploy/measurements/README.md) (`local-offload-chaos*.md`) |
| Flow diagram | `docs/architecture.md` section 8 |
| Bridge rules | [`deploy/bridge/README.md`](../../deploy/bridge/README.md) |
| Robot side nodes | [`src/vacuum_detection`](../../src/vacuum_detection/README.md) |

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Needs the local cluster | `kill_detector.sh` deletes a Pod | start with `tools/k3s.sh up` and a Ready detector |
| Host-network outsider probes | hang on a shared host graph | not part of the isolation check |
| Time to OPEN in the recorded run | 1.47 to 2.52 s, the 2.0 s bound was missed once in five | see the measurements report |
| Not verified here | read from headers, not run | |
