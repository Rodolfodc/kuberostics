# Chaos test manual: killing the cloud detector

This manual walks through the detector fault-injection test from a clean machine to the report. For what each script is,
see [README.md](README.md). For the recorded results, see
[`deploy/measurements/local-offload-chaos.md`](../../deploy/measurements/local-offload-chaos.md).

## What the test shows

The robot can run object detection locally (a light model, in hot standby) or in the cloud (a larger model in a Kubernetes
Pod). A selector node (`detection_selector`) uses the cloud result while it is healthy and falls back to the local one when it
is not, through a circuit breaker plus age filters. The test deletes the cloud detector Pod several times and measures:

| Measure | Meaning |
|---|---|
| Time to OPEN | from the kill until the breaker opens and the robot uses the local detector (the bound is 2.0 s) |
| Time to CLOSED | from the kill until the breaker closes again, after the Pod is back and stable |
| Dropped frames | frames without a detection while the breaker was still closed, plus age-filter drops |
| Stamp order | whether the output detections keep monotonically increasing timestamps |

Everything runs in Docker on one machine against the local k3d cluster. No simulator is needed.

## Before you start

| Need | How to get it |
|---|---|
| Docker | installed and running (`scripts/setup_env.sh --check`) |
| Local cluster `kuberostics` up | `tools/k3s.sh up`, then `tools/k3s.sh -n vacuum-cloud get pods` shows the `detector` Pod `Running` |
| Detector Pod deployed | created by Terraform (`tools/tf.sh apply`), or `scripts/render-detector-local.sh --model yolo11n.pt` then `tools/k3s.sh apply -f tools/chaos/local-logs/detector-local.json` |
| Detector image | `scripts/build-detector-local.sh --distro jazzy` (about 5 GB, built locally, never on CI) |
| Weights for the robot side | `yolo11n.pt` and `sample.jpg` in `tools/chaos/local-logs/weights/` (a local, git-ignored folder) |

Use the light model (`yolo11n`) in the cloud Pod. The large model (`yolo11x`) on CPU takes 1 to 1.4 s per frame, cannot
keep up with 2 frames per second, and the breaker never closes again, which is a limit of the hardware and not of the selector.

## Steps

Run all commands from the repository root.

| Step | Command | What to expect |
|---|---|---|
| 1. Start the robot side | `tools/chaos/local_robot.sh start --distro jazzy` | A container `chaos-robot` (synthetic camera, image throttle, local detector, selector) and a Zenoh bridge sidecar `chaos-robot-bridge` |
| 2. Check status | `tools/chaos/local_robot.sh status` | Both containers `Up` |
| 3. Check isolation | `tools/chaos/check_dds_isolation.sh --distro jazzy` | Every line `PASS`; exit code 0. It proves the only path between robot and cluster is the bridge |
| 4. Watch the Pod (second terminal) | `tools/k3s.sh -n vacuum-cloud get pods -w` | The detector Pod disappears and comes back |
| 5. Inject the faults | `tools/chaos/kill_detector.sh --kills 5 --distro jazzy --settle 40 --robot-container chaos-robot` | Asks for confirmation before each deletion (add `--yes` to skip). Takes about 4 minutes for 5 kills |
| 6. Read the report | `tools/chaos/local-logs/<timestamp>/report.md` | Per-kill times to OPEN and CLOSED and the drop counters |
| 7. Stop | `tools/chaos/local_robot.sh stop` | Removes both containers |

Useful during a run: `tools/chaos/local_robot.sh logs` prints the robot-side logs.

Useful options of `kill_detector.sh`: `--kills N` (how many deletions), `--settle S` (seconds to wait after the Pod is Ready so
the breaker can close; keep it above 3 s plus margin), `--out DIR` (where to write the results), `--robot-container NAME`
(record from inside the robot-side network, recommended).

## Following the run in the log panel

`scripts/log-panel.sh` opens a read-only tmux panel with one window per theme (robot, bridges, cloud, cluster, ROS). It
only reads: `tail`, `kubectl get/logs` through `tools/k3s.sh`, and `ros2 topic echo`. Nothing in it changes the run.

| Action | Command |
|---|---|
| Open the panel | `scripts/log-panel.sh -s chaos-panel` |
| Only the cluster window, no ROS window | `scripts/log-panel.sh -s chaos-panel --no-ros` |
| See the tmux commands without running them | `scripts/log-panel.sh --dry-run` |
| Detach without closing | `Ctrl+b`, then `d` |
| Close the panel | `scripts/log-panel.sh -s chaos-panel --kill` |

## Reading the result

| Column in `report.md` | Good | Worth a look |
|---|---|---|
| to OPEN | 1.5 to 2.0 s (the breaker threshold is 1.5 s) | above 2.0 s: the bound was missed, as in one of the five recorded kills (2.52 s) |
| to CLOSED | the Pod restart time (about 32 s) plus the stability window (3 s) | much longer: the cloud detector is too slow for the image rate |
| dropped stale | 0 | above 0: the age filter rejected frames |
| stamp violations | 0 | above 0: output order broke |
| mode | the robot mode must not change | `UNVERIFIED` when the run has no mode publisher, as in the recorded run |

One run of 5 kills is an observation, not a statistical result. The recorded run was measured on ROS 2 Jazzy only.

## Troubleshooting

| Symptom | Likely cause | What to do |
|---|---|---|
| `robot side is not up` | step 1 not run | `tools/chaos/local_robot.sh start` |
| Detector never becomes Ready | image missing on the node, or weights not downloaded | `tools/k3s.sh -n vacuum-cloud describe pod -l app=detector`; rebuild or import the image (`tools/k3s.sh import`) |
| Breaker never opens | the bridge does not see the robot nodes | start the robot side first, the bridge after the nodes (the script does this), then rerun |
| Breaker never closes | cloud model too heavy for the image rate | use `yolo11n` in the cloud Pod |
| Analysis cannot find the bag | run did not finish | see `tools/chaos/local-logs/<timestamp>/` logs |

Raw bags, `kills.csv` and logs stay in `tools/chaos/local-logs/` (git-ignored). Only written results are tracked. The pure
analysis has unit tests that need only Docker: `scripts/test-chaos-tools.sh`.
