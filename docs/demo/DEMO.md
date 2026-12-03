# Demo script for the presenter

Read this top to bottom while presenting. Install and run details: [`../INSTALL-AND-RUN.md`](../INSTALL-AND-RUN.md). Every
segment is a table: step, command, what the audience sees, what to say, expected duration, fallback.

## Where things live

| What | Where | In the repo |
|---|---|---|
| This script, install guide | `docs/demo/DEMO.md`, `docs/INSTALL-AND-RUN.md` | yes |
| Robot demo helper `demo.sh` (`setup`, `stack`, `cleaning`, ...) and `watch.py` | `<project folder>/demo/` (the folder above the repository) | no, local helper |
| Kubernetes demo `demo-k8s.sh` and cheat sheet `DEMO-K8S.md`, rehearsal logs `k8s-rehearsal/` | `<project folder>/demo/` | no |
| Manual SLAM session helper `slam.sh` | `<project folder>/slam-live/` | no |
| RL explanation and live edits | `docs/demo/rl-explained.md`, `docs/demo/rl-live-edits.md` | branch `docs/rl-demo-guide`, not merged when this was written (check `ls docs/demo`) |
| Architecture diagrams | `docs/architecture.md`, `docs/diagrams/render/*.svg` | yes |

## Time budget (about 25 minutes, plus questions)

| # | Segment | Minutes |
|---|---|---|
| 1 | Architecture | 2 |
| 2 | Robot in the simulator | 7 |
| 3 | SLAM on a short route | 3 |
| 4 | Kubernetes and the cloud cycle | 6 |
| 5 | YOLO detection | 3 |
| 6 | RL | 4 |
| - | Questions | open |

Run segment 4's slow step (the training Job, 10 to 17 minutes) in a second terminal before segment 2 starts and come back to it.

## Preflight checklist

| When | Check | Command | Done |
|---|---|---|---|
| A day before | Environment complete | `scripts/setup_env.sh --check` ends with `Environment ready.` | [ ] |
| A day before | Tests green on both distros | `scripts/test-docker.sh` (last recorded: `docs/STATUS.md`) | [ ] |
| A day before | Robot models present (not in git) | `ls .sim/myRobot.ttm .sim/myRobotLaserFixed.ttm`; if missing, section 5 of the install guide | [ ] |
| A day before | `scene_house.ttt` next to the repository folder | `ls ../scene_house.ttt` | [ ] |
| A day before | Robot container built once | `<project folder>/demo/demo.sh setup` (apt, rosdep, colcon: minutes, needs internet) | [ ] |
| A day before | Cloud images built and loaded into k3d, offline-ready | `<project folder>/demo/demo-k8s.sh preload` (1 min; checks digests); see `DEMO-K8S.md`, "Before the day" | [ ] |
| A day before | Docker-host images for the k8s script | `docker pull eclipse-mosquitto:2.0.20 curlimages/curl:8.11.1 hashicorp/terraform:1.13.5 python:3.13-slim` | [ ] |
| A day before | Detector image (5 GB, local only) and weights | `docker image inspect vacuum-detector:jazzy`; `yolo11n.pt` and `yolo11x.pt` files on disk (weights are not in git or the image; download once with internet) | [ ] |
| A day before | Baked candidate for the cloud cycle | the 17-minute bake in `DEMO-K8S.md` | [ ] |
| A day before | Plan B video recorded | section "If everything fails" | [ ] |
| An hour before | Docker disk | `docker system df`; free several GB (the images above are large) | [ ] |
| An hour before | Old containers cleaned | `docker ps`; remove stale demo containers yourself (`docker rm -f vacdemo-jazzy`); do not remove containers you do not recognize | [ ] |
| An hour before | Ports free | `ss -ltn 'sport = :23000'` prints no listener; `tools/sim.sh status` says `not running` | [ ] |
| An hour before | Firewall rule on 23000-23099 | `sudo scripts/setup-tools.sh` (lasts until reboot) | [ ] |
| An hour before | Clean simulator | `tools/sim.sh stop` then `SIM_HEADLESS=0 tools/sim.sh start` and `.venv/bin/python tools/sim_bench/bridge_live_setup.py` (do this fresh: a stopped or reloaded scene can hang) | [ ] |
| An hour before | ROS domain | `ROS_DOMAIN_ID=232` is what `demo.sh` uses (max 232 for Fast DDS); no other ROS graph on 232 | [ ] |
| An hour before | llama.cpp | not needed; leave it stopped to free RAM and GPU | [ ] |
| Five minutes before | Wi-Fi off test | disconnect the network, then `<project folder>/demo/demo-k8s.sh status` and `docker image inspect` of every image still work; reconnect only if you need a download | [ ] |
| Five minutes before | Screen | display scaling, font size, terminals open: A host simulator, B stack, C watch, D second terminal for the cloud | [ ] |
| Five minutes before | Window with `docs/architecture.md` and the SVGs open | | [ ] |

## 1. Architecture (2 minutes)

| 1.1 | open `docs/diagrams/render/a1-overview.svg` | the overview: simulator on the host, ROS containers, modules, cloud | CoppeliaSim runs on the host, reached only over ZeroMQ; the robot cleans without network (Art. VII); the cloud only improves it | 40 s | `docs/architecture.md` section 1 (Mermaid renders on GitHub) |
| 1.2 | `a2-control-and-motion.svg` | supervisor, `CoverRoom` / `Escape` actions, `twist_mux`, `/myRobot/cmd_vel` | one gate to the wheels: only `twist_mux` publishes velocity; stop is a priority input fed by `stop_guard` (`docs/stop-guard.md`) | 40 s | `architecture.md` section 2 |
| 1.3 | `a4-cloud-async-cycle.svg` | robot to MQTT, S3, training Job, approval, back to the robot | robot uploads only when charged; a person approves; weights load only when charged | 40 s | `architecture.md` section 4 |

Extras if asked: `a3-perception-offload.svg` (YOLO offload), `f6-dock-flow.mmd`, `end-to-end-architecture.svg`, and the
standalone explainers in `docs/diagrams/archify/`. Rendering needs `scripts/render-diagrams.sh` (Docker); SVGs are already in
| Step | Command | What the audience sees | What to say | Time | Fallback |
|---|---|---|---|---|---|
`docs/diagrams/render/`.

## 2. Robot in the simulator (7 minutes)

What `demo.sh` does (read from the script; its `sim` section was **never tested**, and the rest was not re-run for this page):

| Subcommand | What it does |
|---|---|
| `setup` | (re)creates container `vacdemo-jazzy` from `osrf/ros:jazzy-desktop-full` (host network, domain 232, localhost discovery), copies `src/`, runs rosdep and `colcon build --packages-up-to vacuum_bringup vacuum_sim_bridge`; prints `SETUP OK` |
| `stack` | `skeleton.launch.py with_ia368ii:=false with_wheel_bridge:=false with_teleop:=false`: supervisor, managers, `twist_mux`, `stop_guard`, and the **stub** coverage, escape and stuck nodes; no Nav2, no dock server |
| `cleaning` / `idle` | publish `CLEANING` / `IDLE` at 5 Hz on `/myRobot/behaviour/mode` (stands in for the IA368II `behaviour_server`, which is off) |
| `watch` | `demo/watch.py`: prints one line whenever the submode or the commanded velocity changes |
| `submode` | `ros2 topic echo /myRobot/behaviour/submode` |
| `stuck` | publishes one `StuckEvent` with cause `BUMPER` on `/myRobot/stuck` |
| `fail [succeed]` | sets the escape stub's `outcome` to `fail` (default) or `succeed` |
| `reset` | calls `/myRobot/supervisor/reset` (releases the stop lock after ESCAPE_FAILED) |
| `vel` | `ros2 topic echo /myRobot/cmd_vel` |
| `graph` | node list, supervisor lifecycle state, actions, and the publishers of `/myRobot/cmd_vel` |
| `teleop` | `teleop_twist_keyboard` remapped to `/myRobot/mux/teleop`, 0.2 m/s and 0.6 rad/s; needs a terminal |
| `sim` | on the host: `SIM_HEADLESS=0 tools/sim.sh start`, then `bridge_live_setup.py` (robot loaded, solid walls, simulation started) |
| `bridges` | `ros2 launch vacuum_sim_bridge sim_bridges.launch.py` (scan, vision, wheels, odometry, charging-base beacon) |
| `rviz` | `xhost +local:` then `rviz2` in the container |
| `shell` | interactive shell in the container |
| `stop` | removes the container and runs `tools/sim.sh stop` |

Honest scope: the `stack` above runs **stubs**. Coverage, stuck and escape are state-machine behaviour (`SubmodeMachine`), not
real cleaning. With `bridges` running the stub commands reach the simulated wheels. Docking, charging and undocking need the
Nav2 and dock stack, which `demo.sh stack` does not start; the live dock run is a different helper chain
(`tools/sim_bench/dock_run_up.sh`, `dock_run_stack.sh`, image `nav2dev:jazzy`, which is not defined in this repository), so show
that part from recorded results.

| Step | Command | What the audience sees | What to say | Time | Fallback |
|---|---|---|---|---|---|
| 2.1 | `demo.sh sim` (terminal A, host) | CoppeliaSim opens the House with the robot; the window is black or frozen (display is turned off on purpose) | the simulator is on the host; walls were not solid in the scene, so a setup script makes them solid at run time (original scene untouched) | 1 min | `tools/sim.sh stop`, then `demo.sh sim` again; never `stopSimulation` in the GUI (hangs the Remote API). Plan B video |
| 2.2 | `demo.sh bridges` (terminal B) | bridge nodes start | our bridges replace the stock ones with the same names (D-27) | 20 s | skip: the state machine still demonstrates without motion |
| 2.3 | `demo.sh stack` (terminal C), then `demo.sh graph` | node list, supervisor `active`, `/myRobot/cmd_vel` has one publisher: `twist_mux` | all nodes are lifecycle nodes under a manager; one publisher to the wheels (Art. VI) | 40 s | `demo.sh shell`, `ros2 node list` |
| 2.4 | `demo.sh watch` (terminal D), then `demo.sh cleaning` in another | `state mode=CLEANING submode=...` then `cmd_vel linear=+0.15` | the orchestrator mode becomes a submode; the coverage action drives through the mux | 1 min | `demo.sh submode` and `demo.sh vel` show the same data raw |
| 2.5 | `demo.sh stuck` | submode ESCAPING, `cmd_vel` reverse (-0.10) then turn (0.80), then back to coverage | a stuck event starts the scripted escape action; it returns to cleaning when the escape succeeds | 1 min | repeat; the stub `outcome` default is `succeed` |
| 2.6 | `demo.sh fail`, then `demo.sh stuck` | ESCAPE_FAILED, `cmd_vel` goes to zero (stop lock), a notification | if escape fails the robot stops and asks for help: `stop_guard` keeps feeding zero velocity | 1 min | `demo.sh graph` shows the lock is a mux input |
| 2.7 | `demo.sh reset`, then `demo.sh fail succeed` | lock released, robot returns to NONE or coverage | a person releases the lock | 30 s | restart `demo.sh stack` |
| 2.8 | dock, charge, undock: show `tools/sim_bench/DOCKING_SIM_VALIDATION.md` and `f6-dock-flow.svg`; `demo.sh idle` shows the idle mode the dock-when-idle rule reacts to | recorded: docking from three start poses, CHARGING, CHARGED, undock | dock strategy is pluggable (`opennav` default, `stub`, `ia368ii`); recorded run: 5 of 5 docks and 5 of 5 undocks with solid walls, Jazzy, ground-truth odometry, GUI mode with display off | 1 min 30 s | Plan B video; do not try the dock live unless it was rehearsed |

Cleanup after the segment: `demo.sh stop`.

## 3. SLAM on a short route (3 minutes)

Status to say out loud: **SLAM is not on `main`.** `mapping.launch.py` with `slam_toolbox` is PR #95 (open when this was
written), the validation notes and drive scripts are PR #103 (open). If #95 is merged, run the live route; if not, show the
saved result. Check: `gh pr view 95 --json state`.

| Step | Command | What the audience sees | What to say | Time | Fallback |
|---|---|---|---|---|---|
| 3.1 | if #95 is merged: `skeleton.launch.py ... mapping:=true sim_slowdown:=5 maps_dir:=<dir>` in the container, with `demo.sh sim` and `demo.sh bridges` running; the manual helper is `<project folder>/slam-live/slam.sh` (`setup`, `sim`, `bridges`, `stack`, `teleop`, `save`, `stop`) | `rviz` map growing as you drive with `demo.sh teleop` | the map comes from `slam_toolbox` on the laser scan; the robot is driven by teleop at 0.2 m/s | 1 min 30 s | show the saved map image from the validation run (kept outside the repo) |
| 3.2 | save with the map-save service (`/myRobot/map/save`) | a saved occupancy grid | the map is saved by name and reloaded later | 30 s | same image |
| 3.3 | say the limits (table below) | | loop closing is OFF on purpose: with it on, the same route diverged (yaw 1.35 rad, steps up to 2.4 m); the matcher alone gave a usable map | 1 min | |

Limits, from `tools/sim_bench/SLAM_SIM_VALIDATION.md` (on PR #103; one route, one run per configuration):

| Item | Result |
|---|---|
| Route | 16 waypoints, 1223 s of wall time, 6 of the 10 House rooms |
| Shipped defaults (loop closing off) | median occupied cell 0.10 m from the House walls, no double walls, final pose 0.02 m from ground truth, map saved |
| Strict TF criteria | not met: transient `map -> odom` excursion up to 0.64 m at the north end of the narrow room, back to 0 by t+399 s |
| Loop closing on | diverged; stays off |
| Conditions | Jazzy only, ground-truth odometry (no wheel slip), `sim_slowdown` 5 (real-time factor about 0.17), solid walls, GUI mode with display off |
| Room segmenter | found 2 regions, not the rooms driven |

## 4. Kubernetes and the cloud cycle (6 minutes)

The scripted demo and its timings are in `<project folder>/demo/DEMO-K8S.md` (outside the repo; rehearsal 2026-12-03:
`up` 1 min 40 s, `cycle` 16.9 min (1016 s, `timings.tsv`) live or 8.3 min prebaked, `approve` 7 s, `offline` 20 s, `down` 21 s). Do not
re-document it here; follow its table. Segment times in this page other than segment 4 (rehearsed) are the author's budget, not measured. Start `cycle` in a second terminal right after `up` and talk through the rest.

| Step | Command | What the audience sees | What to say | Time | Fallback |
|---|---|---|---|---|---|
`demo-k8s.sh` depends on `tools/k3s.sh start` and related verbs from PR #114 and on the broker PVC from PR #115 (needed by `offline`); both are still open, so until they merge the script's `DEMO_REPO` defaults to the worktree `wt-demo-k8s` (origin/main plus PRs 104, 114, 115). After they merge, set `DEMO_REPO` to the main checkout.

| Step | Time | Caveat |
|---|---|---|
| `down` | 21 s | on a `main` without #114, `tools/k3s.sh down` deletes the cluster instead of stopping it |

| 4.1 | `demo-k8s.sh up`, then `status` | Terraform creates 22 resources; Pods Ready; Services with NodePorts | the whole cloud is code: Terraform plus manifests on a local k3d cluster; secrets are generated, not in git | 1 min 40 s | the saved `k8s-rehearsal/up.log` |
| 4.2 | `demo-k8s.sh cycle` (second terminal) | robot spools 40 stuck events, uploads only on CHARGED; ingestion stores them; trap Job, training Job, twin Job, `eval.json` with sha256 | the robot never trains; it uploads scans of where it got stuck, only while docked; the cloud trains a candidate | runs in the background | `cycle --prebaked`; `k8s-rehearsal/cycle-run*.out` |
| 4.3 | `demo-k8s.sh approve` (or `approve --override`) | 401 without credentials, forged token refused, real approve 200, replay refused; robot downloads on CHARGED then `not_modified` | a person approves | 7 s | `approve --manual` prints the URL and lets you click |
| 4.4 | approval page in the browser | form with run id, weights sha256, evaluation | see "approval dashboard" below | 1 min | |
| 4.5 | `demo-k8s.sh offline` | broker off, robot sync fails, spool kept, broker back, spool drains | cloud is optional (Art. VII); nothing lost, the robot keeps its last approved policy | 20 s | rerun |

Approval dashboard facts to state (from `deploy/cloud/approval/` and `DEMO-K8S.md`):

| Fact | Detail |
|---|---|
| Who logs in | the human operator, HTTP basic auth; there is no robot registration |
| How robots authenticate | MQTT user and password, one user per robot named like its `robot_id`; ACL lets a robot publish only under its own prefix |
| What a robot can read | anonymous read of `policies/approved/` only; `candidates/` is refused (403) |
| Form protection | single-use token bound to run id, weights sha256 and eval sha256; expires after 15 minutes (`TOKEN_TTL_S`) |
| Replicas | one (Mosquitto, MinIO, DynamoDB Local, ingestion, approval: no HA); reached by `kubectl port-forward` on 127.0.0.1 only |
| Below the criterion | no Approve button; only a recorded override with a reason |

## 5. YOLO detection (3 minutes)

Two detectors, same topic contract (`docs/architecture.md` section 3, spec 009a): a local `detector_local` with `yolo11n` (small,
runs on the robot as hot standby) and `detector_cloud` with `yolo11x` in the K3s Pod `detector` (accurate, CPU-slow). The
`detection_selector` circuit breaker picks one and publishes `/myRobot/perception/detections`; the `projector` on the robot adds depth and TF.
Only compressed RGB leaves the robot.

| Step | Command | What the audience sees | What to say | Time | Fallback |
|---|---|---|---|---|---|
| 5.1 | show `a3-perception-offload.svg` | the offload flow | RGB only leaves the robot; depth stays; selector falls back to the local detector when the cloud is slow or gone | 40 s | `architecture.md` section 3 |
| 5.2 | local detector: `ros2 launch vacuum_detection detection.launch.py offload:=false local_weights:=yolo11n.pt` in the detector image (needs weights; `backend:=null` runs without any) | `ros2 topic echo /myRobot/perception/detections/local` shows `Detection2DArray` | yolo11n is fast and runs locally | 1 min | `backend:=null` shows the chain with no boxes |
| 5.3 | Pod: `scripts/render-detector-local.sh --model yolo11x.pt`, `tools/k3s.sh apply -f <file>`, then `tools/k3s.sh -n vacuum-cloud logs deployment/detector -f` | Pod logs of `detector_cloud` and the bridge sidecar; `/myRobot/perception/detections/cloud` | the same node in a Pod; yolo11x is more accurate but takes about 1.0 to 1.4 s per frame on CPU, too slow for 2 Hz on this machine | 1 min | the recorded run in `deploy/measurements/local-offload-chaos.md` |
| 5.4 | optional: `tools/chaos/kill_detector.sh --kills 5 --robot-container chaos-robot` | breaker opens and closes when the Pod dies | the robot keeps detecting locally | 40 s | the measurement note; one of 5 kills was over the 2.0 s bound |

Notes: `kill_detector.sh` also needs the local cluster and a robot container. the detector image is about 5 GB and local only (never GitHub Actions); weights are not in git or the image. The recorded
Pod run used yolo11n on CPU, not yolo11x. The detector image was built and run for Jazzy only. This segment was not rehearsed for
this page: all commands are unverified here.

## 6. RL (4 minutes)

Follow [`rl-explained.md`](rl-explained.md) (what the policy is and how it trains) and [`rl-live-edits.md`](rl-live-edits.md)
(what to change live), both by another author on branch `docs/rl-demo-guide`. Commands to start a run are in section 8 of the
install guide (`rl/run.sh ...`). Say the limit up front: the learned policy is below the scripted escape, and the scripted escape
stays the default.

## Likely questions and short answers

| Question | Short answer |
|---|---|
| Why a simulator on the host and not in Docker? | the simulator is a host install; the ROS side is in Docker (host network) and reaches it over ZeroMQ port 23000 (D-14) |
| Why not the simROS2 plugin? | not used (D-14); Python bridge nodes talk ZeroMQ |
| How is the robot kept from driving into trouble when something crashes? | only `twist_mux` publishes velocity; `stop_guard` feeds zero into a priority-250 input while the stop lock is on (D-22) |
| Why is the simulator so slow? | the full robot with laser and Kinect runs at about 0.17x to 0.19x real time; hence `sim_slowdown` on all wall-clock timeouts |
| Does it work on both ROS distros? | last recorded in Docker (`docs/STATUS.md`): Lyrical 1041 tests, 0 failures; Jazzy 1041 with 1 failure, not re-run (the `vacuum_coverage` whole-package flake behind it was root-caused and fixed by PR #113, merged to main, so the Jazzy re-run is pending); simulator runs are Jazzy only |
| What is cloud for? | retraining the escape policy from uploaded stuck scans, and YOLO offload; the robot cleans without it (Art. VII) |
| Who approves new weights? | a person, on the approval page; the robot loads them only in mode CHARGED |
| Is the learned policy better than the scripted escape? | no, it is below it; the strict criterion (008-R23) usually rejects short-budget candidates; the scripted escape stays |
| Does it map the house? | not on `main`; SLAM is PR #95 and validated on one route; loop closing is off |
| Why K3s and Terraform? | the cloud side is code, reproducible on a local k3d cluster; never applied to a remote cluster |
| Where are the secrets? | generated, kept out of git and images; Kubernetes Secrets created out of band |
| Why is the detector image not in CI? | about 5 GB (CPU torch); built locally only |
| What did you reuse? | the 2025S2 `IA368II` packages, pinned by commit, read-only (Art. II); adapted by submodes, remapping and replacement nodes |
| Can you add a new dock strategy? | yes: a manifest in `src/vacuum_dock/strategies/` and the conformance suite `dock_strategy_check` |

## Honest limits

| Area | Limit |
|---|---|
| Dock | validated on Jazzy with solid walls only; Lyrical and `dock_strategy:=ia368ii` never run in the simulator; doors, furniture and roof are not solid |
| `docs/STATUS.md` | its "docking not validated" lines predate the recorded dock runs in `tools/sim_bench/DOCKING_SIM_VALIDATION.md`; trust the validation note and say it was recorded in the simulator |
| Cleaning | no full cleaning cycle with the real coverage on a real map is recorded in the simulator (T514 to T517) |
| Learned policy | below the scripted escape; `strategy` default is `scripted` |
| SLAM | not on `main`; loop closure unproven (off); one route, ground-truth odometry, Jazzy only |
| Simulator | about 0.17x real time with the full robot; the demo stack uses stubs |
| Cloud, override record | `approved/escape_policy.json.override.json` is readable anonymously like the rest of `approved/` |
| Cloud, MinIO | root credentials used by ingestion, Jobs and the approval page of this local cluster; images are frozen `bitnamilegacy` builds without security updates |
| Cloud, sha256 | binds an evaluation to its weights but does not authenticate it; anyone who can write `candidates/` could write both |
| Cloud, availability | single replica and one node for everything; used nonces live in memory |
| Cloud, robot side | the real `vacuum_cloud_sync` classes run against the live broker; the ROS `cloud_sync` node and a real docking sequence were not run together |
| Detection | yolo11x on CPU is too slow for 2 Hz; the recorded chaos run used yolo11n, Jazzy only; one of 5 kills exceeded the 2.0 s bound |
| IA368II on Lyrical | does not run (Q-04); Lyrical runs use `with_ia368ii:=false` |

## If everything fails (plan B)

| Situation | Do this |
|---|---|
| Simulator will not start or hangs | `tools/sim.sh stop`, start again once; if it fails, play the pre-recorded screen capture of the robot (record it a day before: `demo.sh sim`, `bridges`, `stack`, `watch`, `cleaning`, `stuck`) |
| ROS container or build breaks | no live graph: use the diagrams, `docs/STATUS.md`, and the test result lines from `scripts/test-docker.sh lyrical` (`Summary: N tests, 0 errors, 0 failures`) |
| Cloud demo breaks | play `k8s-rehearsal/*.log` and `*.out`, or the saved `up.log`; open `DEMO-K8S.md` and walk the table |
| No network, image missing | `docker save` it on another machine, `k3d image import` here (`DEMO-K8S.md`, step 0) |
| Everything fails | present from the report numbers: Lyrical 1041 tests, 0 failures; Jazzy 1041 with 1 failure, not re-run, flake fixed by PR #113 (`docs/STATUS.md`), dock 5 of 5 (`DOCKING_SIM_VALIDATION.md`), SLAM map median 0.10 m (`SLAM_SIM_VALIDATION.md`), cloud cycle timings (`DEMO-K8S.md`), RL result (`rl-explained.md`); state which were simulator-validated, which unit-tested, which cloud-validated |
