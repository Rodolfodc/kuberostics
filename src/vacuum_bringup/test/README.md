# test (vacuum_bringup)

Tests of the launch files, configs and the sequencer. Three kinds: pure pytest (no ROS graph), structure tests that
build a launch description without launching it, and live-graph tests (`launch_testing` or processes started by the test).

## What it does

Structure and config tests are fast and need no simulator. Live-graph tests start real Nav2, `twist_mux`, the
supervisor and stubs, with a probe node playing the orchestrator and `fake_robot.py` playing the sim bridges.
Each graph module uses its own `ROS_DOMAIN_ID` from `graph_support.domain_for` (range 100 to 129; the sequencer
graph test uses 130 to 159) and localhost discovery (Art. X). Waits are condition waits, not sleeps.

## Layout

| File | Role | Kind |
|---|---|---|
| `graph_support.py` | `Probe` (rclpy node plus recorders), `domain_for`, `assert_latency`; not a test module | support |
| `nav_support.py` | map, launch description and `NavProbe` for the Nav2 tests | support |
| `fake_robot.py` | script: unicycle on `/myRobot/mux/nav`, `/myrobot/odom`, TF, empty `/scan` | support |

## Tests

| File | What it covers | Requirements |
|---|---|---|
| `test_manager_sequencer.py` | pure `ManagerSequencer`: success, failures, shutdown, timeouts, `GuardWatch` | 005-R35 to R37; D-26; Art. VIII |
| `test_sequencer_graph.py` | real Nav2 managers, real sequencer, dummy nodes; five clean starts, one failing node per manager, stop_guard lost, shutdown order (from the monotonic times the dummy nodes print) | 005-R35 to R38 |
| `test_node_classification.py` | every launch node is plain-listed or managed | 005-R35, R39, D-26 |
| `test_skeleton_launch.py` | structure of `skeleton.launch.py` | 001-R01, R02, R10 to R13, R23; 005-R28, R33; 012-R20, R21; D-03 to D-06, D-13, D-22, D-27 |
| `test_skeleton_nav_launch.py` | Nav2 wiring in the skeleton, `cloud` wiring | 001-R09; 005-R19, R34, R35, R39; 009b-R01 |
| `test_dock_wiring.py` | dock remaps, manager names, supervisor parameters, fallback | 012-R20 to R25, R34, R71 |
| `test_map_tf_launch.py` | structure of `map_tf.launch.py` | 003-R05 |
| `test_robot_radius.py` | `robot` hand-off, costmap radius overlay | 011-R01, R06 |
| `test_slowdown.py` | `slowdown.py` and the launch argument | 005-R19, R34 |
| `test_nav_config.py` | YAML and BT checks (180 s `Timeout`, no recovery nodes, stamped flag) | 005-R19, R23, R34; D-13 |
| `test_twist_mux_config.py` | `twist_mux.yaml` against `topics.yaml` | 001-R10, R11, R18, R20; 005-R23; D-22 |
| `test_yaml_duplicate_keys.py` | no duplicate YAML keys in the contract and configs | 005-R35; Art. I |
| `test_package_cycles.py` | no dependency cycle among `vacuum_*` packages | 001-R01; Art. X |
| `test_graph_scenarios.py` | skeleton live: nodes active, single `cmd_vel` publisher, stuck, stop lock | 001-R02, R03, R06 to R08, R10, R11; Art. VI |
| `test_graph_escape_fail.py`, `test_graph_escape_hang.py` | escape `fail` and `hang` (timeout shortened to 3 s), stop lock vs teleop | 001-R06, R07, R09 to R11, R16, R22 (fail); 001-R09, R10, R16 (hang) |
| `test_graph_ia368ii.py` | with IA368II nodes; skips when `myrobot_bringup` is not installed | 001-R01 to R03, R12; D-04; Art. II |
| `test_skeleton_mapping.py` | structure of `skeleton.launch.py` with `mapping:=true`: node order in `lifecycle_manager_core` (mapping before supervisor, then dock additions), `map_tf` conflict, `map_file` without `mapping` | 003-R05, R26 |
| `test_graph_mapping.py` | skeleton live with `mapping:=true` (SLAM mode): `lifecycle_manager_core` brings up `slam_toolbox`, `map_saver`, `room_segmenter`; `slam_toolbox` alone publishes `/map` | 003-R05, R26 |
| `test_graph_map_tf.py` | TF chain `map -> my_robot_odom -> base_footprint` | 003-R05 |
| `test_graph_nav_sequenced.py`, `test_graph_nav_sequenced_off.py` | sequencer with and without `nav:=true` | 005-R19, R34, R35 |
| `test_graph_real_nodes.py` | `real_nodes:=true`, one publisher on `mux/escape` | 001-R01; 005-R28, R33, R38; Art. VI |
| `test_graph_cloud.py`, `test_graph_cloud_failure.py` | `cloud:=true` active with empty `mqtt_host`; cloud failure leaves the core active | 009b-R01, R04 (cloud); 009b-R01, D-09, Art. VII (failure) |
| `test_nav_graph.py`, `test_nav_timeout.py`, `test_nav_slowdown_graph.py` | real Nav2 on the fake robot: goal reached, cancel silences `mux/nav`, `Timeout` aborts, scaled timeouts | 005-R19, R23, R29, R34 |
| `test_nav_sim_live.py` | Nav2 against CoppeliaSim; skipped unless `VACUUM_SIM_LIVE=1`; sim-operator only | 005-R19, R23, R34; Art. V |

Run all: `scripts/test-docker.sh lyrical` (or `jazzy`). One pure file, no ROS needed:
`cd src/vacuum_bringup && python3 -m pytest test/test_manager_sequencer.py`. Other single live tests: not verified here.

## Specs and requirements

001, 003-R05, 005, 009b-R01, 011, 012 (see the table).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Publishing the mode or teleop from the probe | valid only with `with_ia368ii:=false` (else `behaviour_server` owns the mode) | keep it false in graph tests |
| Latency asserts | measured from the supervisor `Submode.stamp`, tolerance grows with scheduling jitter (about 0.75 s idle, ceiling 1.75 s) | use `graph_support.assert_latency` |
| `test_graph_scenarios.py` | tests run in name order and share one graph | do not reorder or run one alone |
| `test_nav_sim_live.py` | needs CoppeliaSim | ask the sim-operator, do not start the simulator |
| Hang test | uses `escape_timeout_s` 3 s, not the 20 s default | the default is tested elsewhere (supervisor) |
