# vacuum_dock

Docking (spec 012) as a pluggable strategy behind the Nav2 action pair `/myRobot/dock` (`DockRobot`) and `/myRobot/undock` (`UndockRobot`).

## What it does

- Chain: `supervisor` (state DOCKING) -> `DockRobot` / `UndockRobot` goals -> the chosen strategy's `docking_server` -> `/myRobot/mux/docking` -> `twist_mux` -> `/myRobot/cmd_vel`.
- A strategy is a manifest in `strategies/` naming the nodes to start. Built in: `opennav` (default: stock Nav2 `opennav_docking` plus our `dock_pose_estimator`), `stub` (worked example, never moves) and `ia368ii` (no nodes: the legacy `autodocking_server` baseline).
- `dock_pose_estimator` turns the charging-base beam (strength, angle) into a docked-base pose for the stock server; `dock_monitor` adds common telemetry for any strategy.
- The conformance suite (`dock_strategy_check`) probes a strategy over the ROS graph with a fake kinematic world; no simulator needed. The pure `core/` classes and the nodes run on the robot; `conformance`, `checks_*`, `fake_nav`, `dock_world_adapter` are test tooling.

## Layout

| Path | Role | Main classes/functions | Kind |
|---|---|---|---|
| `vacuum_dock/` | the Python package, see its README | | |
| `vacuum_dock/core/` | pure logic, see its README | | pure |
| `launch/` | `dock.launch.py`, one strategy alone with its managers | | launch |
| `test/` | pytest suite, see its README | | |
| `strategies/*.yaml` | manifests: `name`, `manager` (`nav` or `core`), `nodes`, `timeout_params` (scaled by `sim_slowdown`), `profile_adapter` | | data |
| `config/opennav_docking.yaml` | static parameters of the stock `docking_server` (plugin, controller limits, timeouts); dock database and `staging_x_offset` are generated from the robot profile and merged by the launch | | data |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/` | ament_python package; `setup.py` installs `launch/`, `config/`, `strategies/` and the four console scripts | | build |

## ROS interface

All nodes are `LifecycleNode`s (managers: `lifecycle_manager_core`, or `lifecycle_manager_nav` for the stock server). Contract: `specs/000-system/contracts/topics.yaml`.

| Node | Topic / interface | Type | Direction | Purpose |
|---|---|---|---|---|
| `dock_pose_estimator` | `/myRobot/charging_base/strengthSignal` | `std_msgs/Float32` (profile `ia368ii`) | in | beam strength, 0.0 = no beam |
| `dock_pose_estimator` | `/myRobot/charging_base/relativeAngle` | `std_msgs/Float32` | in | beam angle |
| `dock_pose_estimator` | TF `map` -> `base_link` | tf2 | in | robot pose |
| `dock_pose_estimator` | `/myRobot/dock/detected_pose` | `geometry_msgs/PoseStamped` | out | docked-base pose for the stock plugin |
| `dock_pose_estimator` | `/myRobot/telemetry/dock_pose_estimator` | `diagnostic_msgs/DiagnosticArray` | out | telemetry |
| `dock_monitor` | `/myRobot/dock/_action/status`, `.../feedback`, `/myRobot/undock/_action/status`, result services | `action_msgs/GoalStatusArray`, feedback, get_result | in / client | derive goal events and error codes |
| `dock_monitor` | `/myRobot/telemetry/docking_server` | `DiagnosticArray` | out | strategy telemetry, named dependency errors |
| `dock_stub` (as `docking_server`) | `/myRobot/dock`, `/myRobot/undock` | `nav2_msgs/action/DockRobot`, `UndockRobot` | action server | stub strategy, no motion |
| `dock_stub` | strength topic | `Float32` | in | contact detection |

| Parameter | Node | Default | Meaning |
|---|---|---|---|
| `rate_hz` | estimator | 10.0 | publish rate of the detected pose |
| `signal_timeout_s` | estimator, stub | 0.6 (stub param default; manifest scales it by `sim_slowdown`) | age after which the beam counts as lost |
| `no_beam_policy` | estimator | `prior` | `prior` publishes the profile pose, `silent` nothing |
| `stale_anchor_warn_m` | estimator | 15.0 | WARN when the robot is farther than this from the odom origin (the odom dock anchor may be stale, 012-R27) |
| `strength_topic`, `angle_topic`, `base_frame` | estimator | see topics above, `base_link` | inputs and frame; the dock frame is the profile `dock.frame_id` (`my_robot_odom`, 012-R27) |
| `telemetry_rate_hz` | estimator, monitor | 1.0 | telemetry period |
| `dock.*` keys | estimator | from `DockProfile` defaults | the dock block of the robot profile |
| `strategy`, `dock_action`, `undock_action` | monitor | `opennav`, `/myRobot/dock`, `/myRobot/undock` | what to watch |
| `contact_strength`, `initial_perception_timeout` | stub | profile contact strength, 2.0 | success threshold and wait before failing |

The stock server runs with the remaps in `launch_support.DOCKING_REMAPS`: `cmd_vel` -> `/myRobot/mux/docking`, `dock_robot` -> `/myRobot/dock`, `undock_robot` -> `/myRobot/undock`, `battery_state` -> `/myRobot/battery_state`, `detected_dock_pose` -> `/myRobot/dock/detected_pose`. `dock_strategy_check <name>` is a CLI, not a node.

## How it works

- Select with `dock_strategy:=<name>` on `skeleton.launch.py` or `dock.launch.py`. `decide_launch` (D-45): an explicit strategy that cannot start fails the launch with the reason; the implicit default (`opennav`) falls back to `ia368ii` with `beacon:=ia368ii` and an ERROR log, so the robot still runs.
- A strategy that needs the dock goal cannot start with `beacon:=ia368ii` (random values) and, under the `nav` manager, needs `nav:=true`.
- `DetectionPolicy`: a beam younger than `signal_timeout_s` with strength > 0.0 gives the pose from `BeaconPoseEstimator`; otherwise the profile pose (`prior`) or nothing (`silent`). 0.0 means no beam (D-41).
- `dock_config.scale_timeouts` multiplies the wall-clock timeouts named in the manifest by `sim_slowdown` (>= 1, finite) for a slow simulator.
- The dock plugin is `SimpleNonChargingDock`: the charging plugin refuses to undock a server that has not docked since its start, and the robot starts docked. It reads no battery state. This differs from the text of 012-R16 and C13b and needs a spec amendment. Consequence: an `UndockRobot` goal always backs out, also when the robot is not in the dock.
- Known finding of the stock server (`conformance.KNOWN_STOCK_FINDINGS`, reported as FAIL): deactivating it during staging does not cancel its `NavigateToPose` goal (012-R05, C06); cancelling the dock goal does.
- `dock_strategy_check` prints SKIP, never PASS, for each row of `conformance.NOT_IMPLEMENTED` that did not run (`strategy_check.report`). Which rows run depends on the strategy, see the table below. The name is misleading: C06 to C09, C12, C13, C17, C21 to C23 and C26 are implemented (in `checks_*` and `conformance.py`) and appear in the dict only so the stub reports them as skipped.

| Strategy | Runs (`conformance.run_checks`) | Rows | SKIP |
|---|---|---|---|
| `stub` | `_graph_checks` | C01 to C05, C10, C11, C13b, C14, C20, C26 | C06 to C09, C12, C13, C17, C21 to C23 (stock server only), C25 |
| `opennav` | `_server_checks` | all of the above plus C06 to C09, C10b, C12, C13, C13a, C17, C21 to C23 | C25 (and C26 when `topics.yaml` is unreachable) |
| `ia368ii` | none (no `docking_server`, goal disabled) | C18 only | not applicable |

- `dock_stub` rules: a dock goal succeeds when the beam strength is fresh (`signal_timeout_s`), else it ends with `FAILED_TO_DETECT_DOCK` (904) after `initial_perception_timeout`; goals are rejected while inactive.

## Tests

See `test/README.md`. Whole package, both distros: `scripts/test-docker.sh` (or `lyrical`, `jazzy`). One file: `python3 -m pytest test/<file>` from this folder (pure tests only; others need ROS; not verified here).

## Specs and requirements

Spec 012 (`specs/012-dock`): 012-R01 to R78, decisions D-37 to D-45; D-13 (unstamped Twist); spec 001 for the supervisor DOCKING wiring.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Nav2 on Lyrical | `enable_stamped_cmd_vel` defaults to true | `config/opennav_docking.yaml` sets it false (D-13); keep it |
| `odom_topic`, `rotate_to_dock_timeout` on Jazzy | parameters do not exist | harmless, Jazzy ignores them |
| `UndockRobot` while not docked | still backs out (non-charging plugin) | accepted; amend 012-R16 in the spec |
| Motion from a strategy node | would break the mux rules | publish only `/myRobot/mux/docking`; `dock_stub` publishes none |
| `beacon:=ia368ii` with a dock-goal strategy | random beam values | use `beacon:=sim` |
| Conformance row list | tables in older docs may lag the code | trust `conformance.py`; the stub/`opennav` split is in "How it works" |
