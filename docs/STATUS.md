# Project status: what runs today

This page describes the tree of `main` at `e9eb95d` (2026-12-03): docking (PR #89) and the escape policy wiring (PR #77) are merged. It was first written on 2026-11-29 and
edited since; the test results below are from 2026-12-03 (commit `d548519`). Open pull requests are not in `main` and are not
described as present (SLAM, #95, is merged; see `vacuum_mapping` below). The dock-when-idle rows are corrected for PR #74, which is merged. Per-task status: `specs/*/tasks.md`. Diagrams of what is built:
`docs/architecture.md`, sections 10 and 11. "Not verified" means nothing in this repository measured it.

## Per package

| Package | What is real | What is a stub, opt-in or missing | Tests (both distros in Docker) |
|---|---|---|---|
| `vacuum_interfaces` | `Submode`, `StuckEvent`, `Notification`, `OffloadStatus`, `Room`, `RoomArray`, `Escape`, `CoverRoom`, `Explore`, `SetRoomLabel` (equal to `contracts/interfaces.md`) | - | build only |
| `vacuum_supervisor` | `supervisor` LifecycleNode over the pure `SubmodeMachine`: COVERING, ESCAPING, ESCAPE_FAILED with the stop lock, EXPLORING (003-R14), cover_room/explore feedback watchdog with Nav2 cancel (005-R34), dock-request rows (005-R30), `battery_dock_threshold` (default 0.5, 0 disables: docking requested at or below it in CLEANING, same path as dock-when-idle, notification `BATTERY_LOW_DOCK`), dock request retried indefinitely (`dock_retry_period_s`, `DOCK_REQUEST_FAILED` every 3 attempts, `DOCK_REQUEST_OK`) | EXPLORING needs `explore_on_start` (default false, no launch sets it); `dock_after_coverage` defaults to true (dock whenever idle, owner decision of 2026-11-29, T520 option B, PR #74 merged); no watch of the sequencer telemetry (005-R37) | pytest + rclpy node tests |
| `vacuum_safety` | `stop_guard` (zero `Twist` at 10 Hz on `mux/stop` while locked, D-22) | - | pytest + node + SIGINT tests |
| `vacuum_stubs` | stubs of `coverage_server`, `escape_server`, `stuck_detector` (spec 001) | they are the default of `skeleton.launch.py` | pytest + node tests |
| `vacuum_dock` | spec 012: pluggable dock strategy behind the Nav2 actions `/myRobot/dock` and `/myRobot/undock`; strategies `opennav` (default), `stub`, `ia368ii`; lifecycle nodes `dock_pose_estimator`, `dock_monitor`, `dock_stub`; `dock_strategy_check` conformance CLI; `launch/dock.launch.py` | selected with `dock_strategy:=<name>`; the stock server cancels no staging goal on deactivation (known finding); the dock plugin is `SimpleNonChargingDock`, which differs from 012-R16 (spec amendment pending); rows in `conformance.NOT_IMPLEMENTED` are not run; not run in CoppeliaSim | pytest + conformance + node tests |
| `vacuum_coverage` | real `coverage_server` (lanes, `NavigateToPose` goals, tracker), real `escape_server` (`EscapeScript`, fallback sweep), real `stuck_detector` (`StuckCore`); `stuck_escape.launch.py`, `coverage.launch.py`; `escape_policy.py` toolbox (D-31, wired in `escape_server` by PR #77) | opt-in through the skeleton (`real_coverage`, `real_nodes`); escape `strategy` defaults to `scripted`; `strategy:=policy` with `policy_path` is wired (`PolicyHolder`, `PolicyEscapeSession`; weights load only in CHARGED) and has pytest, node and launch tests, not run in the simulator with a trained policy; speed limits are placeholders until T503; not tuned in the simulator (T514 to T517) | pytest + node + launch tests |
| `vacuum_bringup` | `skeleton.launch.py`, `twist_mux.yaml`, `nav.launch.py` + `nav2_params.yaml` + `nav_bt.xml` (Nav2 on `mux/nav`), `map_tf.launch.py`, `dock_wiring` and the `dock_strategy` / `start_docked` arguments of the skeleton (spec 012), `lifecycle_sequencer` (`ManagerSequencer`), `sim_slowdown` scaling | sequencer opt-in (`with_sequencer`); `map_source:=slam` is a placeholder that fails; the IA368II half of the graph tests skips without the checkout (T014, T023) | pytest, launch-description tests, live-graph tests with real Nav2 and fakes |
| `vacuum_sim_bridge` | same-name CoppeliaSim bridges for `myRobotLaser.ttm` (scan, vision, wheels, odometry + TF), D-27; `my_robot_charging_base_node`, the simulated charging-base beacon of spec 012 (`beacon:=sim` default of `sim_bridges.launch.py`, needs the `dock.*` block of the robot profile) | plain nodes (D-27 exception awaits the owner); not started by the skeleton except the wheel bridge (`wheel_bridge:=vacuum`) | pytest with a fake `SimClient`; `test_sim_live.py` needs CoppeliaSim (skipped) |
| `vacuum_mapping` | pure cores (`RoomSegmenter`, `RoomTracker`, `RoomLabeler`, `FrontierFinder`, `MapDiff`), `room_segmenter` node (segment, save, set_label, rooms file), `exploration_server` node and `exploration.launch.py` | `mapping.launch.py` with `slam_toolbox` (`skeleton.launch.py mapping:=true`, loop closing off, PR #95); no `odom_tf_bridge` (not needed, D-27); SLAM validated in the simulator on Jazzy only, usable map but the strict TF-step criteria are not met (`tools/sim_bench/SLAM_SIM_VALIDATION.md`); Lyrical not run in the simulator | pytest + node + launch + kill tests |
| `vacuum_grid` | `GridView` | - | pytest |
| `vacuum_detection` | `detector` (ultralytics or `null` backend), `detection_selector` (circuit breaker, age and watermark), `image_throttle`, `projector`; `detection.launch.py` (`offload`, `with_projector`, `autostart`, own `lifecycle_manager_optional`) | not part of the skeleton; the YOLO weights are not in the repo; the cloud side needs the local k3d cluster | pytest + node + launch tests (backend `null`) |
| `vacuum_cloud_sync` | `cloud_sync` node (spool, MQTT upload, approved-weights download, spec 009b) and `cloud_sync.launch.py` with an optional own manager | not part of the skeleton; the cloud side needs the local k3d cluster; not run end to end here (not verified) | pytest + node tests |
| `vacuum_contract_tests` | `contract.py` generated from `topics.yaml`; live checks against the skeleton (`test_live_launch.py`, T022) | IA368II-owned interfaces need the checkout (T023) | pytest + live launch test |

Outside `src/`: `docker/detector` (cloud detector image, built locally only), `infra/` (Terraform module, validated
offline, never applied to a remote cluster), `deploy/k8s` templates, `tools/chaos` (Pod kill and rosbag analysis),
`tools/sim_bench` (live-run helpers, local only).

## How to launch

Inside a ROS container built from this workspace (Docker first; see `CLAUDE.md`). The skeleton does **not** start the
scan, vision or odometry bridges, and does not start a `map_server`.

```bash
# skeleton with stubs, no simulator, no IA368II checkout
ros2 launch vacuum_bringup skeleton.launch.py with_ia368ii:=false with_wheel_bridge:=false with_teleop:=false

# real nodes, Nav2 under the sequencer, static map TF, our wheel bridge, slow simulator
# (as in tools/sim_bench/full_live_launch_all.sh; needs CoppeliaSim, the scan and odometry bridges and a map_server)
ros2 launch vacuum_bringup skeleton.launch.py nav:=true map_tf:=true real_nodes:=true with_sequencer:=true \
    with_teleop:=false with_ia368ii:=false wheel_bridge:=vacuum sim_slowdown:=6.0

# detection chain alone, no cloud (offload:=true adds image_throttle; with_projector:=true adds the projector)
ros2 launch vacuum_detection detection.launch.py offload:=false backend:=null
```

`sim_slowdown` (default 1.0) multiplies the wall-clock limits of Nav2, `coverage_server`, `escape_server`,
`stuck_detector` and the supervisor `escape_timeout_s`; through the skeleton it must be **>= 1.0** (the launch fails
otherwise). It does not scale the sequencer timeouts, the `twist_mux` input timeouts, the wheel bridge `cmd_timeout`,
the supervisor discovery, watchdog and dock timeouts, or the selector thresholds. Use about 1 / real-time factor.

Full-robot live run (local only, Jazzy): `tools/sim_bench/full_live_up.sh <worktree> <IA368II checkout>` builds the
container `fullrobot-jazzy`; `tools/sim_bench/full_live_launch_all.sh` runs inside it (bridges, `map_server`, skeleton
as above). The simulator itself: `SIM_HEADLESS=0 tools/sim.sh start`.

Cloud, local k3d only (Jazzy, never a remote cluster): `tools/k3s.sh up`; build `vacuum-detector:jazzy` from
`docker/detector/Dockerfile` and `k3d image import`; `scripts/render-detector-local.sh` renders the manifest and
`tools/k3s.sh apply -f <file>` applies it (asks for confirmation); `tools/chaos/local_robot.sh start` starts the robot side
(synthetic camera, throttle, local detector, selector, bridge sidecar); `tools/chaos/kill_detector.sh --kills 5
--robot-container chaos-robot` runs the kill test. The header of `local_robot.sh` refers to
`scripts/offload-local-run.sh` for the weights and still says the projector hangs; that script does not exist in the
repository and the hang is fixed (`f74e7ef`), but the chaos run was not repeated with the projector.

## Known limits

- **Slow simulator.** CoppeliaSim runs far below real time with the full robot: about 0.09x with the laser model
  (1.5 to 1.9 steps/s, `src/vacuum_bringup/README.md`) and about 0.19x in the full-robot live run (comment in
  `tools/sim_bench/full_live_launch_all.sh`); neither is a committed measurement. Hence `sim_slowdown`.
- **D-11 not met for RL.** The plan 001 rule (>= 200 steps/s to train in the simulator) holds only for a robot without
  laser and Kinect, headless. The escape policy is therefore to be trained in a 2D environment (D-29, proposed, spec 008
  not on this branch). The RL work is done by the project owner personally; agents do not start it.
- **IA368II battery drains too fast for the slow simulator.** The pinned `myrobot_server.py` drains 0.002 per 0.2 s
  tick in CLEANING (0.01 per wall second), and `behaviour_server.py` switches to AUTODOCKING at 0.25 (hard-coded, read-only; the supervisor's `battery_dock_threshold`, default 0.5, requests docking earlier): about 75 s of
  wall time, about 14 s of simulated time at 0.19x. The live runs therefore start the skeleton with `with_ia368ii:=false`
  and publish the mode themselves (`tools/sim_bench/full_live_mode_pub.py`).
- **Docking: simulator run recorded, no full cleaning cycle.** `vacuum_dock` (spec 012) is on `main`, with `opennav` as the default strategy; the D-45 acceptance run in CoppeliaSim is in `tools/sim_bench/DOCKING_SIM_VALIDATION.md` (not re-run for this edit). The `ia368ii` strategy is the legacy baseline, driven by the IA368II `autodocking_server`, whose `myrobot_server` fakes the base signal at random in AUTODOCKING (D-08). The dock request is
  decided (owner, 2026-11-29: dock when idle, `stop` on `/myRobot/start_stop`, PR #74, merged). After charging
  the IA368II latch keeps the robot in CHARGED until an external `start` (a dock job, a cloud request or a person); no
  scheduler package exists in this repository.
- **No full cleaning cycle recorded** in the simulator (T514 to T517 have no recorded result).
- **SLAM integrated with limits.** `mapping:=true` runs `slam_toolbox` (PR #95); the default map frame is still the identity static transform. Jazzy only in the simulator; TF steps up to 0.64 m; loop closing off (`tools/sim_bench/SLAM_SIM_VALIDATION.md`).
- **Cloud.** Q-06 awaits the owner (the bridge is an assumption). The detector image was built and run only for Jazzy;
  the Lyrical image was not built. No remote cloud apply. The local chaos run did not meet 009a-R15 (one kill took 2.52 s
  to OPEN against 2.0 s) and did not check the mode; Lyrical not run. yolo11x on CPU is too slow for 2 Hz (about 1.0 to
  1.4 s per frame).
- **IA368II on Lyrical.** `my_robot_pkg` nodes do not run on Lyrical (Q-04); the IA368II graph tests skip in Docker and CI.
- **Sequencer opt-in.** Without `with_sequencer:=true` the managers start unordered.
- **Future work:** plan cleaning from the dock with the saved map needs a frame anchored at the dock and a fix for
  odometry drift between cycles (spec 000, section 8).

## How to reproduce the tests

```bash
scripts/test-docker.sh                 # Jazzy (osrf/ros:jazzy-desktop-full) and Lyrical (ros:lyrical-ros-base)
scripts/test-docker.sh lyrical         # one distro
scripts/test-docker.sh jazzy --cpus=1  # CPU-starved run, shows timing-sensitive graph tests
scripts/repeat-test-docker.sh jazzy <package> '<pytest -k expr>' 20
scripts/check-cloud.sh                 # Terraform fmt/validate, manifest render and policy checks, no cluster
scripts/render-diagrams.sh             # diagrams, mermaid-cli in Docker
```

Simulator tests are marked and skipped unless enabled (`VACUUM_SIM_LIVE=1`, run by the sim-operator); the IA368II
graph test skips without the checkout.

Result of `scripts/test-docker.sh <distro> --cpus=4` (one container per distro, run one after the other; 32-CPU host shared
with a simulator session, load average 2.6 before and 5.4 after the Jazzy run, 3.1 before and 2.2 after the Lyrical run) on the
tree of `d548519`, 2026-12-03:

| Distro | Summary |
|---|---|
| Jazzy | 1714 tests, 0 errors, **1 failure**, 12 skipped. The failure: `vacuum_coverage` `test_coverage_server_node.py::test_R21_pose_sampler_feeds_the_tracker_while_the_decision_loop_is_blocked` ("map, TF and the Nav2 action server never became ready and stayed ready", a readiness wait of the test). Re-run of the whole package with `scripts/repeat-test-docker.sh jazzy vacuum_coverage . 1 4`: 396 tests, passed, so it is intermittent (flaky), not a deterministic defect. It is the same readiness wait that failed on 2026-11-29 in another test of the file, so PR #113 did not remove it entirely |
| Lyrical | 1714 tests, 0 errors, 0 failures, 12 skipped |

Per package (identical test counts on both distros; the only difference is the Jazzy failure above):

| Package | Tests | Failures (Jazzy / Lyrical) | Skipped |
|---|---|---|---|
| `vacuum_bringup` | 259 | 0 / 0 | 2 |
| `vacuum_cloud_sync` | 121 | 0 / 0 | 0 |
| `vacuum_contract_tests` | 33 | 0 / 0 | 4 |
| `vacuum_coverage` | 396 | 1 / 0 | 0 |
| `vacuum_detection` | 154 | 0 / 0 | 0 |
| `vacuum_dock` | 100 | 0 / 0 | 0 |
| `vacuum_grid` | 11 | 0 / 0 | 0 |
| `vacuum_mapping` | 156 | 0 / 0 | 0 |
| `vacuum_safety` | 19 | 0 / 0 | 0 |
| `vacuum_sim_bridge` | 165 | 0 / 0 | 6 |
| `vacuum_stubs` | 26 | 0 / 0 | 0 |
| `vacuum_supervisor` | 274 | 0 / 0 | 0 |
