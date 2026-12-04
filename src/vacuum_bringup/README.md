# vacuum_bringup

Launch files and configuration of the system, plus the lifecycle sequencer (spec 005, D-26).

## What it does

This package is the composition root: it starts every other package in one graph and owns no motion logic. The
chain it wires is `behaviour_server` (IA368II) -> `supervisor` -> `coverage_server` / `escape_server` ->
`twist_mux` -> `/myRobot/cmd_vel` -> wheel bridge -> CoppeliaSim. Everything here runs on the robot side (the
simulator host); `cloud_sync` is only included with `cloud:=true`. Pure Python helpers (`slowdown.py`,
`costmap_radius.py`, `manager_sequencer.py`) are tested without ROS; the launch files and `sequencer_node.py` are glue.

## Layout

| Path | Role | Main classes/functions | Pure or glue |
|---|---|---|---|
| `launch/skeleton.launch.py` | the whole system, one command (001-R01); see "Skeleton launch arguments" | `launch_arguments`, `core_nodes`, `sequencer_nodes`, `cloud_actions`, `nav_include`, `twist_mux_node`, `wheel_bridge_node` | launch glue |
| `launch/nav.launch.py` | Nav2 `controller_server`, `planner_server`, `bt_navigator` (+ optional `lifecycle_manager_nav`) | `slowed_files`, `radius_file`, `_nodes` | launch glue (overlay files in a temp dir) |
| `launch/map_tf.launch.py` | static identity `map -> my_robot_odom` | `static_map_tf_node`; `map_source:=slam` raises and points to `mapping:=true` | launch glue |
| `vacuum_bringup/manager_sequencer.py` | ordered start/stop of the lifecycle managers, failure rules | `ManagerSequencer`, `GuardWatch`, `default_specs`, `MANAGER_ROLES` | pure Python |
| `vacuum_bringup/sequencer_node.py` | `lifecycle_sequencer` executable | `SequencerNode`, `main` | ROS glue (plain node) |
| `vacuum_bringup/dock_wiring.py` | dock strategy and beacon decisions as launch Substitutions (012-R20 to R25, R71) | `decision`, `ia368ii_remaps`, `ManagerNames`, `DockGoalEnabled`, `StartDocked`, `strategy_actions`, `beacon_actions` | launch glue (decision logic is in `vacuum_dock.launch_support`) |
| `vacuum_bringup/slowdown.py` | scales wall-clock timeouts of the Nav2 YAML and BT for a slow simulator | `parse_factor`, `scale_nav_params`, `scale_bt_xml`, `NAV_TIMEOUT_PARAMS` | pure Python |
| `vacuum_bringup/costmap_radius.py` | writes `robot_radius` into both costmaps (011-R06) | `parse_radius`, `set_robot_radius` | pure Python |
| `vacuum_bringup/dummy_lifecycle_node.py` | test helper `LifecycleNode` (`fail_on_activate`) | `DummyLifecycleNode` | ROS glue, tests only |
| `config/twist_mux.yaml` | mux inputs, priorities, timeouts, `use_stamped: false`, `lock_stop` lock | -- | data |
| `config/lifecycle_core.yaml` | `lifecycle_manager_core`: `node_names` (stop_guard, coverage_server, escape_server, stuck_detector, supervisor), `service_timeout: 60`, `bond_timeout: 0` | -- | data |
| `config/lifecycle_nav.yaml`, `lifecycle_optional.yaml`, `lifecycle_sequencer.yaml` | nav manager (3 Nav2 nodes), optional manager (empty `node_names`; the launch does not read it: with `cloud:=true` it passes `[cloud_sync]` inline, and `test_node_classification.py` checks the file), sequencer order and timeouts | -- | data |
| `config/nav2_params.yaml`, `config/nav_bt.xml` | Nav2 parameters (one file for Jazzy and Lyrical) and the behaviour tree with the 180 s `Timeout` | -- | data |
| `config/node_classification.yaml` | machine-readable list of plain (non-lifecycle) nodes, with reasons (005-R39) | -- | data |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/vacuum_bringup` | ament_python metadata; installs `config/*.yaml`, `config/*.xml`, `launch/*.py`; console scripts `lifecycle_sequencer`, `dummy_lifecycle_node`; `resource/` is the ament index marker | -- | build files |
| `test/` | see `test/README.md` | | |

## ROS interface

Skeleton launch arguments (all are strings; booleans are `true`/`false`). Nodes that always start: `stop_guard`,
`supervisor`, `lifecycle_manager_core`, `twist_mux` (config above, `cmd_vel_out` remapped to `/myRobot/cmd_vel`, the
only publisher of it), and the stubs `coverage_server`, `escape_server`, `stuck_detector` of `vacuum_stubs` (real ones: [`vacuum_coverage`](../vacuum_coverage/README.md); cloud: [`vacuum_cloud_sync`](../vacuum_cloud_sync/README.md); bridges: [`vacuum_sim_bridge`](../vacuum_sim_bridge/README.md)).

| Argument (default) | What it starts or changes |
|---|---|
| `with_ia368ii` (true) | IA368II nodes `myrobot`, `behaviour_server`, `cleaning_server`, `autodocking_server`, `charging_server`, `charged_server` plus their own `lifecycle_manager`. `cleaning_server` cmd_vel goes to the sink `/myRobot/legacy/cleaning_cmd_vel` (D-04); `autodocking_server` to `/myRobot/mux/docking` (D-05), or to `/myRobot/legacy/docking_cmd_vel` when the dock strategy has its own `docking_server`. Not in the Docker test images: tests use false. |
| `with_wheel_bridge` (true), `wheel_bridge` (stock) | `stock`: 2025S2 `my_robot_cmd_vel_node` of `my_robot_pkg` (needs `with_ia368ii:=true`, D-06); `vacuum`: same-name node of `vacuum_sim_bridge` with the robot profile as parameters (D-27). Both read `/cmd_vel` remapped to `/myRobot/cmd_vel`; only one may run. |
| `with_teleop` (false, opt-in) | `teleop_twist_keyboard` named `teleop_keyboard`, `stamped: false`, to `/myRobot/mux/teleop`. Needs a terminal. |
| `nav` (false) | includes `nav.launch.py`; controller output goes to `/myRobot/mux/nav` (priority 60). Needs `/map` and the `map -> my_robot_odom` TF from outside. |
| `map_tf` (false), `map_source` (static) | includes `map_tf.launch.py`; `map_source:=slam` fails the launch and points to `mapping:=true`. |
| `mapping` (false), `map_file`, `map_name`, `maps_dir`, `slam_params_file` | includes `vacuum_mapping` `mapping.launch.py` (spec 003): `slam_toolbox` (`map_file` empty) or `map_server` on `map_file`, plus `room_segmenter`. Its nodes join `lifecycle_manager_core` before the supervisor (003-R26), then the dock additions of `dock_wiring`. It owns `map -> my_robot_odom`, so the launch refuses it together with `map_tf:=true`; `map_file` needs `mapping:=true`. SLAM limits: `vacuum_mapping/README.md`. |
| `real_coverage` (false) | includes `vacuum_coverage` `coverage.launch.py` (`autostart:=false`) and drops the `coverage_server` stub. |
| `real_nodes` (false) | includes `stuck_escape.launch.py`; drops the `escape_server` and `stuck_detector` stubs; implies `real_coverage`. With it, `strategy` (`scripted` default, or `policy`) and `policy_path` reach the real `escape_server`; `policy_path` is the same resolved path `cloud_sync` gets (009b-R07). |
| `sim_slowdown` (1.0) | factor for slow simulators, 1.0 = real time; `skeleton.launch.py` rejects a factor below 1, `nav.launch.py` alone accepts any > 0 (see `launch/README.md`): forwarded to nav, real coverage and real stuck/escape, and used by `SupervisorTimeouts` to scale the supervisor `escape_timeout_s`, `dock_server_wait_s`, `undock_timeout_s`, `dock_feedback_stale_s`. |
| `robot` (myrobot) | robot profile of `vacuum_sim_bridge` (`myrobot`, `p3dx`); `check_robot` fails the launch for an unknown name; its radius goes to nav costmaps and coverage. |
| `dock_strategy` (empty), `beacon` (empty), `beacon_zmq_host` (localhost), `beacon_zmq_port` (23000), `start_docked` (empty) | spec 012 wiring through `dock_wiring.py`: strategy nodes (`docking_server`, `dock_pose_estimator`, `dock_monitor`) are appended to the node lists of the managers, the beacon node `my_robot_charging_base_node` starts for `beacon:=sim`, the supervisor gets `dock_goal_enabled` and `start_docked`. Decision table below. Related: [`../vacuum_dock/README.md`](../vacuum_dock/README.md). |
| `cloud` (false), `cloud_params_file`, `policy_path` | includes `cloud_sync.launch.py` with `with_manager:=false` and starts `lifecycle_manager_optional` with `node_names: [cloud_sync]`; `policy_path` is resolved once to an absolute path (009b-R07). |
| `with_sequencer` (false) | starts `lifecycle_sequencer`; managers get `autostart: false` and the sequencer starts them in order core, nav, optional. |

Dock decision (`vacuum_dock.core.strategy.decide_launch`, called by `vacuum_dock.launch_support.decide`):

| `dock_strategy` | `beacon` | Result |
|---|---|---|
| empty (implicit `opennav`) | empty | `opennav` + beacon `sim` (empty beacon always means `sim`) |
| empty, `opennav` cannot start (e.g. no `nav:=true`, package missing) | any valid | falls back to `ia368ii` and forces `beacon=ia368ii`; ERROR `DOCK_STRATEGY_FALLBACK` |
| `ia368ii` (explicit) | empty | `ia368ii` strategy with beacon `sim` (no fallback logic, nothing forces `ia368ii`) |
| any explicit name that cannot start (e.g. `opennav` with `beacon:=ia368ii`, or without `nav:=true`) | any | the launch fails with the reason |
| any | not `sim` or `ia368ii` | raises, even for the implicit default |

`start_docked` empty means `true` whenever the active strategy has nodes (`dock_goal_enabled`, so `false` for `ia368ii`); an explicit value wins.

Managers and their node lists: `lifecycle_manager_core` = `config/lifecycle_core.yaml` plus names appended by the
dock strategy; `lifecycle_manager_nav` (only with `with_sequencer:=true nav:=true`; else `nav.launch.py` starts its own
with `with_manager:=true`) = `controller_server`, `planner_server`, `bt_navigator` plus strategy names;
`lifecycle_manager_optional` (only with `cloud:=true`) = `cloud_sync`. A Nav2 manager with an empty `node_names`
aborts, so a manager without nodes is never launched. `sequencer_nodes()` creates four `lifecycle_sequencer` Node
actions, one per (nav, cloud) combination, with exactly one condition true, each overriding `managers`.
`lifecycle_sequencer` is a plain node (not lifecycle, D-26); its topics, services and parameters are in `vacuum_bringup/README.md`. Contract: `specs/000-system/contracts/topics.yaml`.

## How it works

- Skeleton conditions are built at description time but strategy-dependent values (remaps, manager lists, supervisor
  parameters) are `Substitution`s evaluated at launch, because the dock decision needs the launch arguments.
- Imports of IA368II, `vacuum_sim_bridge`, `vacuum_dock` and `vacuum_cloud_sync` are lazy, so the launch file builds
  without them (IA368II is not rosdep-installable, Art. II).
- `twist_mux.yaml`: inputs teleop 100, escape 80, nav 60, coverage 50, docking 40, `stop` 250 (fed by
  `stop_guard`), all with 0.5 s timeout; the `lock_stop` lock is 200. Contract and YAML are cross-checked by
  `test_twist_mux_config.py`.
- Overlays (`sim_slowdown`, `robot_radius_m`) are written to temp directories removed at exit; defaults (1.0, 0.0)
  use the shipped files untouched.

## The lifecycle sequencer, Nav2 and `sim_slowdown`

The sequencer detail (start order, failure rules, shutdown, topics, parameters, how to add a manager) is in [`vacuum_bringup/README.md`](vacuum_bringup/README.md); Nav2 (`nav.launch.py`), `map_tf`, `real_coverage`, `real_nodes` and `sim_slowdown` are in [`launch/README.md`](launch/README.md).

Three Nav2 lifecycle managers bring the nodes up: `lifecycle_manager_core` (stop_guard first, supervisor last),
`lifecycle_manager_nav` (only with `nav:=true`) and `lifecycle_manager_optional` (only with `cloud:=true`, node
`cloud_sync`). With `with_sequencer:=true` the `lifecycle_sequencer` starts them in that order and stops them in
reverse; without it only `lifecycle_manager_core` autostarts.

```bash
ros2 launch vacuum_bringup skeleton.launch.py with_sequencer:=true   # default false
```

## RViz2 view

`rviz/vacuum.rviz` (fixed frame `map`) shows the live robot: `/map` (transient local), TF, `/scan` (best effort),
global and local costmaps, the Nav2 `/plan`, `/myRobot/dock/detected_pose` (frame `my_robot_odom`), `/detections_markers`,
and, disabled by default, `/myRobot/coverage/covered`, `/myRobot/map/room_labels` and `/myrobot/odom`.
The costmaps and `/plan` are stock Nav2 outputs (not in the contract); everything else is contract-listed.
It is display only: no publisher, no contract change.

| How | Command |
|---|---|
| inside the stack | `ros2 launch vacuum_bringup skeleton.launch.py ... rviz:=true` (default `false`, headless runs are unaffected) |
| alone | `ros2 launch vacuum_bringup rviz.launch.py [rviz_config:=<file>] [use_sim_time:=true]` |
| from the host | `xhost +local:` once, then `scripts/rviz.sh -d <ROS_DOMAIN_ID>` (throwaway container, host network; same `ROS_AUTOMATIC_DISCOVERY_RANGE` as the stack, default `LOCALHOST`) |

`rviz2` is not an `exec_depend` (it would pull Qt into every test image); install `rviz2` where you use `rviz:=true`.
Tests: `test/test_rviz_config.py`.

## Tests

```bash
scripts/test-docker.sh lyrical        # or jazzy; builds everything and runs every test of src/
cd src/vacuum_bringup && python3 -m pytest test/test_manager_sequencer.py   # pure core, no ROS needed
```

| Kind | Files | Needs |
|---|---|---|
| pure and config | `test_manager_sequencer.py`, `test_slowdown.py`, `test_robot_radius.py`, `test_nav_config.py`, `test_twist_mux_config.py`, `test_node_classification.py` | no ROS graph |
| launch structure | `test_skeleton_launch.py`, `test_skeleton_nav_launch.py`, `test_skeleton_mapping.py`, `test_dock_wiring.py`, `test_map_tf_launch.py`, `test_rviz_config.py` | launch descriptions built, not launched |
| live graph | `test_graph_*.py` (incl. `test_graph_mapping.py`), `test_sequencer_graph.py`, `test_nav_*graph.py`, `test_nav_timeout.py` | rclpy; domains 100 to 129 (sequencer graph 130 to 159) |
| simulator | `test_nav_sim_live.py` | CoppeliaSim, `VACUUM_SIM_LIVE=1`, sim-operator only |

Per-file detail and requirements: [`test/README.md`](test/README.md).

## Specs and requirements

001 (skeleton: R01 to R13), 003-R05, R26 (`map_tf`, `mapping:=true`), 005 (R19, R23, R28, R29, R33 to R39: Nav2, sequencer, node
classification), 009b-R01 (`cloud:=true`), 011-R01 and R06 (`robot`, costmap radius), 012-R20 to R25 and R71 (dock
wiring); decisions D-03, D-04, D-05, D-06, D-13, D-22, D-26, D-27. Per-test detail: `test/README.md`.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `use_stamped` differs by distro for `twist_mux` | a stamped mux would break the unstamped `Twist` contract | keep `use_stamped: false` and `enable_stamped_cmd_vel: false` (D-13) |
| Lyrical `bt_navigator` with the old `error_code_names` | aborts `on_configure` | leave it out of `nav2_params.yaml` |
| Lyrical `controller_server` needs a path handler | dies in `on_configure` without one | keep `nav2_controller::FeasiblePathHandler`; Jazzy ignores the key |
| Nav2 manager with `node_names: []` | aborts at startup | never launch a manager without nodes (`sequencer_nodes`, `cloud_actions`) |
| `with_sequencer:=true` | `lifecycle_manager_core` runs `autostart: false`; without it the YAML `true` is used | start managers only through the sequencer |
| `wheel_bridge` stock and vacuum share a node name | two bridges would both read `/myRobot/cmd_vel` | run only one (the launch conditions guarantee it) |
| `with_ia368ii:=true` in Docker | IA368II is not installed there | tests use `with_ia368ii:=false`; the IA368II graph test skips |
| Both `skeleton.launch.py` and `sim_bridges.launch.py` start a beacon | two publishers on the charging-base topics | give `sim_bridges.launch.py` `beacon:=ia368ii` |
| `map_source:=slam` | launch fails by design | use `mapping:=true` for SLAM, or `static` |
