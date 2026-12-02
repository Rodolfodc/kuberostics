# launch

Launch files of `vacuum_bringup`. Python launch descriptions: glue only, no state machine.

## What it does

`skeleton.launch.py` brings up the whole system and includes the other two (and, by path, launches of
`vacuum_coverage` and `vacuum_cloud_sync`). `nav.launch.py` starts Nav2 as configuration only. `map_tf.launch.py`
publishes the map frame. Arguments and node lists of `skeleton.launch.py` are in `../README.md` ("ROS interface").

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
| `map_source` | static | `static` publishes identity; `slam` raises at startup |

Overlay files go to a temp dir removed at exit of the launch process. Node `bt_navigator` gets the BT path as a
later parameter dict so it overrides the YAML.

## Tests

| File | What it covers | Requirements |
|---|---|---|
| `../test/test_skeleton_launch.py`, `test_skeleton_nav_launch.py` | structure of `skeleton.launch.py` (built, not launched) | 001-R01, R02, R12, R13; 005-R19, R34, R35, R39 |
| `../test/test_map_tf_launch.py` | structure of `map_tf.launch.py` | 003-R05 |
| `../test/test_robot_radius.py`, `test_slowdown.py` | overlays and arguments of `nav.launch.py` | 011-R06; 005-R34 |

## Specs and requirements

001, 003-R05, 005-R19/R23/R34/R35, 011-R06, 012; D-13.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| IA368II packages absent | imports are lazy so the file still builds | do not add top-level imports of them |
| Two bridges with one node name | only one may run | `wheel_bridge` selects it |
| Nav2 manager with empty `node_names` | aborts | never launch it empty |
