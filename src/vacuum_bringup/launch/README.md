# launch

Launch files of `vacuum_bringup`. Python launch descriptions: glue only, no state machine.

## What it does

`skeleton.launch.py` brings up the whole system and includes the other two (and, by path, launches of
`vacuum_coverage` and `vacuum_cloud_sync`). `nav.launch.py` starts Nav2 as configuration only. `map_tf.launch.py`
publishes the map frame. Arguments and node lists of `skeleton.launch.py` are in [`../README.md`](../README.md) ("ROS interface"); the sequencer is in [`../vacuum_bringup/README.md`](../vacuum_bringup/README.md); the launches it includes are documented in [`vacuum_coverage`](../../vacuum_coverage/README.md), [`vacuum_cloud_sync`](../../vacuum_cloud_sync/launch/README.md) and [`vacuum_sim_bridge`](../../vacuum_sim_bridge/README.md).

## Layout

| File | Role | Main functions/classes | Pure or glue |
|---|---|---|---|
| `skeleton.launch.py` | all nodes behind flags; managers, sequencer, mux, bridges | `launch_arguments`, `ia368ii_nodes`, `core_nodes`, `sequencer_nodes`, `cloud_actions`, `nav_include`, `coverage_include`, `stuck_escape_include`, `map_tf_include`, `twist_mux_node`, `wheel_bridge_node`, `vacuum_wheel_bridge_node`, `teleop_node`; Substitutions `SupervisorTimeouts`, `RobotProfileFile`, `RobotRadius`, `ResolvedPolicyPath` | launch glue |
| `nav.launch.py` | `controller_server` (`cmd_vel` -> `/myRobot/mux/nav`), `planner_server`, `bt_navigator`, optional `lifecycle_manager_nav`; `behavior_server`, velocity smoother and collision monitor are not launched | `slowed_files`, `radius_file`, `_nodes` | launch glue |
| `map_tf.launch.py` | static identity `map -> my_robot_odom` (`tf2_ros static_transform_publisher`, named flags for both distros) | `static_map_tf_node`, `_select_source` | launch glue |

## How it works

| Argument of `nav.launch.py` | Default | What it does |
|---|---|---|
| `params_file`, `bt_xml` | `config/nav2_params.yaml`, `config/nav_bt.xml` | Nav2 files |
| `autostart` | true | manager autostart (false under the sequencer) |
| `with_manager` | true | start `lifecycle_manager_nav` here; the skeleton passes false with the sequencer |
| `robot_radius_m` | 0.0 | other than 0: overlay copy with `robot_radius` in both costmaps (011-R06) |
| `sim_slowdown` | 1.0 | other than 1: overlay copies with scaled timeouts (`slowdown.py`) |

| Argument of `map_tf.launch.py` | Default | What it does |
|---|---|---|
| `map_source` | static | `static` publishes identity; `slam` raises at startup and points to `mapping:=true` |

Overlay files go to a temp dir removed at exit of the launch process. Node `bt_navigator` gets the BT path as a
later parameter dict so it overrides the YAML.

## Nav2 in the skeleton (spec 005)

| Item | Detail |
|---|---|
| Nodes | `nav.launch.py` starts `planner_server`, `controller_server` (`cmd_vel` remapped to `/myRobot/mux/nav`), `bt_navigator` and `lifecycle_manager_nav` with `config/nav2_params.yaml` and `config/nav_bt.xml`; no recovery nodes; the whole goal sits under a `Timeout` of 180 s (005-R34) |
| Distros | one YAML serves Jazzy (Nav2 1.3.x) and Lyrical (1.5.x): Nav2 ignores undeclared parameters; differences are in the launch file docstring |
| Include | `skeleton.launch.py nav:=true` (default false). With `with_sequencer:=true` the include starts no manager of its own; `lifecycle_manager_nav` (`config/lifecycle_nav.yaml`) is started by the sequencer after the core manager. Without `nav` no nav manager is launched |
| Empty managers | a Nav2 `lifecycle_manager` with `node_names: []` aborts at startup (exit -6), so none is launched; `lifecycle_manager_optional` is launched only with `cloud:=true` (node `cloud_sync`). `ManagerSequencer` also skips a listed manager that reports no nodes (log `X: no nodes configured, skipped`, telemetry `startup_X_outcome=SKIPPED`) |
| `/map` and TF | come from outside; `map_tf:=true` (or `map_tf.launch.py`) gives a static identity `map -> my_robot_odom` (dead reckoning only); `map_source:=slam` fails and points to `mapping:=true`, which includes `vacuum_mapping` `mapping.launch.py` (SLAM with `slam_toolbox`, loop closing off, or a saved map; its nodes join `lifecycle_manager_core` before the supervisor; refused together with `map_tf:=true`; limits in `vacuum_mapping/README.md`) |
| `bond_timeout` | stays 0.0: the sequencer checks the managers only at startup (005-R36), so a run-time bond break would reset Nav2 while the sequencer says ALL_ACTIVE, and a 4 s bond can break on a loaded runner or the slow simulator. A dead Nav2 node is safe anyway (no goal; the mux input times out) |
| Real nodes | `real_coverage:=true` swaps the coverage stub for the real `coverage_server` (`autostart` false, the core manager starts it); `real_nodes:=true` also swaps the `escape_server` and `stuck_detector` stubs for those of `vacuum_coverage` (`stuck_escape.launch.py`, same node names) and implies `real_coverage` |

### Slow simulator: `sim_slowdown`

With the laser model CoppeliaSim ran at 1.5 to 1.9 steps/s (about 0.09x real time) and every wall-clock timeout
(`use_sim_time` stays false, there is no `/clock`) aborted valid goals. `sim_slowdown:=<factor>` (default `1.0`: the
shipped files are used untouched) multiplies `progress_checker.movement_time_allowance`, the
`costmap_update_timeout` of `controller_server` and `planner_server` and the BT `Timeout` (005-R34) by the factor,
through overlay copies in a temporary directory (`slowdown.py`, pure), so nothing is edited in two places.

| Scaled by `sim_slowdown` | How |
|---|---|
| Nav2 params and BT | `nav.launch.py` overlays; custom `params_file` or `bt_xml` with nothing to scale logs a warning |
| Real coverage, real stuck/escape | the factor is forwarded by `skeleton.launch.py` to `coverage.launch.py` and `stuck_escape.launch.py` |
| Supervisor `escape_timeout_s`, `dock_server_wait_s`, `undock_timeout_s`, `dock_feedback_stale_s` | `SupervisorTimeouts` in `skeleton.launch.py` (`vacuum_supervisor.slowdown`); the skeleton always evaluates it, so it rejects a factor below 1 while `nav.launch.py` alone accepts any > 0 |
| Not passed by the launch | other supervisor parameters (for example `dock_request_timeout_s`, `feedback_stale_s`) keep their defaults |

```bash
ros2 launch vacuum_bringup nav.launch.py sim_slowdown:=11     # 15 s -> 165 s, 180 s -> 1980 s, 1 s -> 11 s
ros2 launch vacuum_coverage coverage.launch.py sim_slowdown:=11   # waypoint_timeout_s 120 -> 1320 s
```

Use the same factor on every launch (factor about 1 / real-time factor).

## Tests

| File | What it covers | Requirements |
|---|---|---|
| `../test/test_skeleton_launch.py` | structure of `skeleton.launch.py` (built, not launched) | 001-R01, R02, R10 to R13, R23; 005-R28, R33; 012-R20, R21; D-03 to D-06, D-13, D-22, D-27 |
| `../test/test_skeleton_nav_launch.py` | Nav2 and cloud wiring in the skeleton, `sim_slowdown` of the supervisor | 001-R09; 005-R19, R34, R35, R39; 009b-R01 |
| `../test/test_dock_wiring.py` | dock strategy and beacon wiring | 012-R20 to R25, R34, R71 |
| `../test/test_map_tf_launch.py` | structure of `map_tf.launch.py` | 003-R05 |
| `../test/test_robot_radius.py`, `test_slowdown.py` | overlays and arguments of `nav.launch.py` | 011-R01, R06; 005-R19, R34 |
| `../test/test_nav_graph.py`, `test_nav_timeout.py`, `test_nav_slowdown_graph.py`, `test_nav_config.py` | real Nav2 on the fake robot: goal reached, cancel silences `mux/nav`, `Timeout` aborts, scaled timeouts read back, YAML and BT checks | 005-R19, R23, R29, R34; D-13 |
| `../test/test_nav_sim_live.py` | the same against CoppeliaSim; `VACUUM_SIM_LIVE=1`, sim-operator only | 005-R19, R23, R34 |

## Specs and requirements

001, 003-R05, 005-R19/R23/R34/R35, 009b-R01, 011-R01/R06, 012; D-13.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| IA368II packages absent | imports are lazy so the file still builds | do not add top-level imports of them |
| Two bridges with one node name | only one may run | `wheel_bridge` selects it |
| Nav2 manager with empty `node_names` | aborts | never launch it empty |
