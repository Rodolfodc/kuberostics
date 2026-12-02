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
| `launch/map_tf.launch.py` | static identity `map -> my_robot_odom` | `static_map_tf_node`; `map_source:=slam` raises (placeholder) | launch glue |
| `vacuum_bringup/manager_sequencer.py` | ordered start/stop of the lifecycle managers, failure rules | `ManagerSequencer`, `GuardWatch`, `default_specs`, `MANAGER_ROLES` | pure Python |
| `vacuum_bringup/sequencer_node.py` | `lifecycle_sequencer` executable | `SequencerNode`, `main` | ROS glue (plain node) |
| `vacuum_bringup/dock_wiring.py` | dock strategy and beacon decisions as launch Substitutions (012-R20 to R25, R71) | `decision`, `ia368ii_remaps`, `ManagerNames`, `DockGoalEnabled`, `StartDocked`, `strategy_actions`, `beacon_actions` | launch glue (decision logic is in `vacuum_dock.launch_support`) |
| `vacuum_bringup/slowdown.py` | scales wall-clock timeouts of the Nav2 YAML and BT for a slow simulator | `parse_factor`, `scale_nav_params`, `scale_bt_xml`, `NAV_TIMEOUT_PARAMS` | pure Python |
| `vacuum_bringup/costmap_radius.py` | writes `robot_radius` into both costmaps (011-R06) | `parse_radius`, `set_robot_radius` | pure Python |
| `vacuum_bringup/dummy_lifecycle_node.py` | test helper `LifecycleNode` (`fail_on_activate`) | `DummyLifecycleNode` | ROS glue, tests only |
| `config/twist_mux.yaml` | mux inputs, priorities, timeouts, `use_stamped: false`, `lock_stop` lock | -- | data |
| `config/lifecycle_core.yaml` | `lifecycle_manager_core`: `node_names` (stop_guard, coverage_server, escape_server, stuck_detector, supervisor), `service_timeout: 60`, `bond_timeout: 0` | -- | data |
| `config/lifecycle_nav.yaml`, `lifecycle_optional.yaml`, `lifecycle_sequencer.yaml` | nav manager (3 Nav2 nodes), optional manager (empty list, not launched from this file), sequencer order and timeouts | -- | data |
| `config/nav2_params.yaml`, `config/nav_bt.xml` | Nav2 parameters (one file for Jazzy and Lyrical) and the behaviour tree with the 180 s `Timeout` | -- | data |
| `config/node_classification.yaml` | machine-readable list of plain (non-lifecycle) nodes, with reasons (005-R39) | -- | data |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/vacuum_bringup` | ament_python metadata; installs `config/*.yaml`, `config/*.xml`, `launch/*.py`; console scripts `lifecycle_sequencer`, `dummy_lifecycle_node`; `resource/` is the ament index marker | -- | build files |
| `test/` | see `test/README.md` | | |

## ROS interface

Skeleton launch arguments (all are strings; booleans are `true`/`false`). Nodes that always start: `stop_guard`,
`supervisor`, `lifecycle_manager_core`, `twist_mux` (config above, `cmd_vel_out` remapped to `/myRobot/cmd_vel`, the
only publisher of it), and the stubs `coverage_server`, `escape_server`, `stuck_detector` of `vacuum_stubs`.

| Argument (default) | What it starts or changes |
|---|---|
| `with_ia368ii` (true) | IA368II nodes `myrobot`, `behaviour_server`, `cleaning_server`, `autodocking_server`, `charging_server`, `charged_server` plus their own `lifecycle_manager`. `cleaning_server` cmd_vel goes to the sink `/myRobot/legacy/cleaning_cmd_vel` (D-04); `autodocking_server` to `/myRobot/mux/docking` (D-05), or to `/myRobot/legacy/docking_cmd_vel` when the dock strategy has its own `docking_server`. Not in the Docker test images: tests use false. |
| `with_wheel_bridge` (true), `wheel_bridge` (stock) | `stock`: 2025S2 `my_robot_cmd_vel_node` of `my_robot_pkg` (needs `with_ia368ii:=true`, D-06); `vacuum`: same-name node of `vacuum_sim_bridge` with the robot profile as parameters (D-27). Both read `/cmd_vel` remapped to `/myRobot/cmd_vel`; only one may run. |
| `with_teleop` (true) | `teleop_twist_keyboard` named `teleop_keyboard`, `stamped: false`, to `/myRobot/mux/teleop`. Needs a terminal. |
| `nav` (false) | includes `nav.launch.py`; controller output goes to `/myRobot/mux/nav` (priority 60). Needs `/map` and the `map -> my_robot_odom` TF from outside. |
| `map_tf` (false), `map_source` (static) | includes `map_tf.launch.py`; `slam` is a placeholder that fails the launch. |
| `real_coverage` (false) | includes `vacuum_coverage` `coverage.launch.py` (`autostart:=false`) and drops the `coverage_server` stub. |
| `real_nodes` (false) | includes `stuck_escape.launch.py`; drops the `escape_server` and `stuck_detector` stubs; implies `real_coverage`. |
| `sim_slowdown` (1.0) | factor > 0 for slow simulators: forwarded to nav, coverage, stuck/escape, and used for the supervisor `escape_timeout_s`, `dock_server_wait_s`, `undock_timeout_s`, `dock_feedback_stale_s` (`SupervisorTimeouts`). |
| `robot` (myrobot) | robot profile of `vacuum_sim_bridge` (`myrobot`, `p3dx`); `check_robot` fails the launch for an unknown name; its radius goes to nav costmaps and coverage. |
| `dock_strategy` (empty), `beacon` (empty), `beacon_zmq_host` (localhost), `beacon_zmq_port` (23000), `start_docked` (empty) | spec 012 wiring through `dock_wiring.py`: strategy nodes (`docking_server`, `dock_pose_estimator`, `dock_monitor`) are appended to the node lists of the managers, the beacon node `my_robot_charging_base_node` starts for `beacon:=sim`, the supervisor gets `dock_goal_enabled` and `start_docked`. The decision is `vacuum_dock.launch_support.decide` (unclear from code here: exact default when both are empty). |
| `cloud` (false), `cloud_params_file`, `policy_path` | includes `cloud_sync.launch.py` with `with_manager:=false` and starts `lifecycle_manager_optional` with `node_names: [cloud_sync]`; `policy_path` is resolved once to an absolute path (009b-R07). |
| `with_sequencer` (false) | starts `lifecycle_sequencer`; managers get `autostart: false` and the sequencer starts them in order core, nav, optional. |

Managers and their node lists: `lifecycle_manager_core` = `config/lifecycle_core.yaml` plus names appended by the
dock strategy; `lifecycle_manager_nav` (only with `with_sequencer:=true nav:=true`; else `nav.launch.py` starts its own
with `with_manager:=true`) = `controller_server`, `planner_server`, `bt_navigator` plus strategy names;
`lifecycle_manager_optional` (only with `cloud:=true`) = `cloud_sync`. A Nav2 manager with an empty `node_names`
aborts, so a manager without nodes is never launched. `sequencer_nodes()` creates four `lifecycle_sequencer` Node
actions, one per (nav, cloud) combination, with exactly one condition true, each overriding `managers`.
`lifecycle_sequencer` is a plain node (not lifecycle, D-26). Contract: `specs/000-system/contracts/topics.yaml`.

| Name | Type | Direction | Purpose |
|---|---|---|---|
| `/myRobot/notifications` | `vacuum_interfaces/msg/Notification` | publishes | `CORE_START_FAILED`, `NAV_UNAVAILABLE`, `OPTIONAL_UNAVAILABLE`, `STOP_GUARD_LOST` |
| `/myRobot/telemetry/lifecycle_sequencer` | `diagnostic_msgs/msg/DiagnosticArray` | publishes | sequencer state and step outcomes |
| `/stop_guard/transition_event` | `lifecycle_msgs/msg/TransitionEvent` | subscribes | detects `stop_guard` leaving active |
| `/<manager>/manage_nodes` | `nav2_msgs/srv/ManageLifecycleNodes` | client | STARTUP, PAUSE, RESET, SHUTDOWN |
| `/<manager>/is_active` | `std_srvs/srv/Trigger` | client | wait until a manager is active |
| `/<node>/get_state`, `/<node>/change_state`; `/<manager>/get_parameters` | `lifecycle_msgs/srv/GetState`, `ChangeState`; `rcl_interfaces/srv/GetParameters` | client | poll `stop_guard`; read a manager `node_names`; deactivate nodes one by one after a nav failure |

| Parameter | Default | Meaning |
|---|---|---|
| `managers` | `[lifecycle_manager_core, lifecycle_manager_nav]` | start order; first must be core; launch overrides it |
| `manager_startup_timeout_s` | 30.0 | wait for each manager to become active |
| `manager_shutdown_timeout_s` | 15.0 | whole shutdown budget, split per step |
| `telemetry_rate_hz` | 1.0 | telemetry period |
| `stop_guard_node` | `stop_guard` | node watched |
| `stop_guard_poll_period_s` | 1.0 | `get_state` poll period |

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


## The lifecycle sequencer

Three Nav2 lifecycle managers bring the nodes up: `lifecycle_manager_core` (stop_guard first, supervisor last),
`lifecycle_manager_nav` and `lifecycle_manager_optional` (the last is not launched while it has no nodes). The `lifecycle_sequencer` starts them in that order, each
one only when the previous one reports `is_active` (or after `manager_startup_timeout_s`), and stops them in
reverse order on shutdown, so `stop_guard` is the last to go down. It is a **plain node on purpose** (D-26): it
only orchestrates managers.

| Piece | File | Role |
|---|---|---|
| `ManagerSequencer` | `vacuum_bringup/manager_sequencer.py` | Pure Python, no ROS imports, never sleeps. Ordered steps, injected `call`, `wait_active`, `clock`, `log`, `notify`. Every step returns a `StepResult` (`OK`, `FAILED`, `TIMEOUT`, `SKIPPED`). |
| `lifecycle_sequencer` | `vacuum_bringup/sequencer_node.py` | Thin node: maps `call` to `/<manager>/manage_nodes` (`nav2_msgs/srv/ManageLifecycleNodes`), `wait_active` to `/<manager>/is_active` (`std_srvs/srv/Trigger`), publishes Notifications and telemetry `/myRobot/telemetry/lifecycle_sequencer`, watches `/stop_guard/transition_event`. A worker thread runs the sequence; SIGINT/SIGTERM trigger the ordered shutdown. |
| `dummy_lifecycle_node` | `vacuum_bringup/dummy_lifecycle_node.py` | Test helper with the parameter `fail_on_activate` (default false). |
| Parameters | `config/lifecycle_sequencer.yaml` | `managers` (order), `manager_startup_timeout_s` (30), `manager_shutdown_timeout_s` (15). Declared in `contracts/topics.yaml`. |
| Node classification | `config/node_classification.yaml` | Machine-readable copy of the table in `docs/lifecycle-managers.md` (005-R39). Keep both in step. |

States: `NOT_STARTED`, `STARTING_CORE`, `STARTING_NAV`, `STARTING_OPTIONAL`, `ALL_ACTIVE`, `FAILED_CORE`,
`DEGRADED_NAV`, `DEGRADED_OPTIONAL`, `SHUTTING_DOWN`. Failure rules (005-R36):

- core fails: nav and optional are not started, ERROR `CORE_START_FAILED`, state `FAILED_CORE`;
- nav fails: the nav manager is reset and every node it left active is then deactivated one by one (the Nav2 manager of Jazzy aborts RESET/PAUSE at the first node that cannot make the transition, so `planner_server` could stay active), WARN `NAV_UNAVAILABLE`, `DEGRADED_NAV`, optional is still tried;
- optional fails: WARN `OPTIONAL_UNAVAILABLE`, `DEGRADED_OPTIONAL`, nothing else is touched;
- `stop_guard` leaves `active` while running (confirmed with `get_state` on every transition event and every `stop_guard_poll_period_s`, because a volatile event can be missed; two unreachable samples in a row also count): nav is paused, ERROR `STOP_GUARD_LOST`, `DEGRADED_NAV`.

Shutdown: reverse order of the managers that were started; one failing stop does not prevent the next; the whole
sequence stays within `manager_shutdown_timeout_s` (each step gets an equal share of what is left).

### Using it

```bash
ros2 launch vacuum_bringup skeleton.launch.py with_sequencer:=true   # default false: lifecycle_manager_core autostarts alone
```

With `with_sequencer:=true` the launch adds the sequencer and, with `nav:=true`, `lifecycle_manager_nav` (`autostart: false`, the three Nav2 nodes); `lifecycle_manager_optional` is not launched until the cloud/MQTT nodes (spec 009) give it nodes (a Nav2 manager with an empty `node_names` aborts), and
`lifecycle_manager_core` starts with `autostart: false`.

### How to add a manager

1. Add its name and role to `MANAGER_ROLES` in `manager_sequencer.py` (a new kind of failure rule goes in
   `ManagerSequencer._on_failure`, with its test).
2. Create `config/lifecycle_<x>.yaml` (`autostart: false`, `bond_timeout: 0.0`, `node_names`).
3. Add it to `managers` in `config/lifecycle_sequencer.yaml`, to the launch (`sequencer_nodes()`), to
   `config/node_classification.yaml` and to `docs/lifecycle-managers.md` (architect).
4. Add a line to `MANAGER_CONFIGS` in `test/test_node_classification.py`.

### Tests

```bash
scripts/test-docker.sh lyrical        # or jazzy; builds everything and runs every test of src/
# the pure core alone, no ROS needed:
cd src/vacuum_bringup && python3 -m pytest test/test_manager_sequencer.py
```

- `test/test_manager_sequencer.py`: the pure core (success path, a manager that never becomes active, nav and
  optional failures, shutdown order, double shutdown, timeouts) with a simulated clock.
- `test/test_node_classification.py`: 005-R39, every node of the launch is on the plain list or managed.
- `test/test_sequencer_graph.py`: live graph with the real Nav2 managers, the real sequencer and dummy nodes: five
  clean starts, one failing node per manager, `stop_guard` lost, shutdown order (read from the monotonic times the dummy nodes print, not from event arrival). Condition waits only; domain IDs 130 to 159.

### Nav2 (spec 005)

`launch/nav.launch.py` starts `planner_server`, `controller_server` (`cmd_vel` remapped to `/myRobot/mux/nav`),
`bt_navigator` and `lifecycle_manager_nav` with `config/nav2_params.yaml` and `config/nav_bt.xml` (no recovery
nodes; the whole goal sits under a `Timeout` of 180 s, 005-R34). One YAML serves Jazzy (Nav2 1.3.x) and Lyrical
(1.5.x): Nav2 ignores undeclared parameters, and the differences are listed in the launch file docstring.
Arguments: `autostart` (default true; false when `lifecycle_sequencer` starts the manager), `with_manager`,
`params_file`, `bt_xml`, `sim_slowdown` (below). `skeleton.launch.py nav:=true` includes it (default `false`, nothing changes without it); with
`with_sequencer:=true` the include starts no manager of its own and `lifecycle_manager_nav` (`config/lifecycle_nav.yaml`:
`controller_server`, `planner_server`, `bt_navigator`) is started by the sequencer after the core manager; without
`nav` no nav manager is launched and the sequencer lists only `lifecycle_manager_core`. A Nav2 `lifecycle_manager` with `node_names: []` aborts at startup (exit -6), so no manager without nodes is launched (`lifecycle_manager_optional` neither, until spec 009); `ManagerSequencer` additionally skips (log `X: no nodes configured, skipped`, telemetry `startup_X_outcome=SKIPPED`, no state change) a listed manager that reports no nodes. `/map` and the `map -> odom` TF come from
outside (`map_tf:=true` on `skeleton.launch.py`, or `map_tf.launch.py`, provides the static identity `map -> my_robot_odom`, dead reckoning only; `map_source:=slam` is a placeholder that fails). `bond_timeout` stays 0.0 on purpose: the sequencer checks the managers only at startup (005-R36), so a bond
break at run time would reset Nav2 while the sequencer still says ALL_ACTIVE, and a 4 s bond can break spuriously on a
loaded runner or the slow simulator. A dead Nav2 node is safe anyway (no goal; the mux input times out).
`real_coverage:=true` swaps the coverage stub for the real `coverage_server` (`autostart` false, the core manager starts it).
`real_nodes:=true` also swaps the `escape_server` and `stuck_detector` stubs for the real ones of `vacuum_coverage` (`stuck_escape.launch.py`, `autostart` false, same node names) and implies `real_coverage`.

#### Slow simulator: `sim_slowdown`

With the laser model CoppeliaSim ran at 1.5 to 1.9 steps/s (about 0.09x real time) and every wall-clock timeout
(`use_sim_time` stays false, there is no `/clock`) aborted valid goals. `sim_slowdown:=<factor>` (default `1.0`,
real time: the shipped files are used untouched) multiplies `progress_checker.movement_time_allowance`, the
`costmap_update_timeout` of `controller_server` and `planner_server` and the BT `Timeout` (005-R34) by the
factor. The launch writes overlay copies of the params and of the BT to a temporary directory
(`vacuum_bringup/slowdown.py`, pure and unit-tested), so nothing is edited in two places:

```bash
ros2 launch vacuum_bringup nav.launch.py sim_slowdown:=11     # 15 s -> 165 s, 180 s -> 1980 s, 1 s -> 11 s
ros2 launch vacuum_coverage coverage.launch.py sim_slowdown:=11   # waypoint_timeout_s 120 -> 1320 s
```

`skeleton.launch.py sim_slowdown:=<factor>` forwards it to both (nav and real_coverage). The overlay directory is removed when the launch exits; a custom `params_file` or `bt_xml` with nothing to scale logs a warning. Use the same factor on both launches (factor about 1 / real-time factor). The supervisor and skeleton timeouts
(`escape_timeout_s`, `dock_request_timeout_s`, `feedback_stale_s`) are not scaled: the skeleton launches only
the stubs, and the real escape and stuck nodes do not exist yet.

- `test/test_slowdown.py`, `test/test_nav_slowdown_graph.py`: the helper, the launch argument and a live Nav2 started
  with `sim_slowdown:=4` (parameters read back from the nodes; domain from `graph_support.domain_for(22)`).
- `test/test_nav_config.py`: YAML and BT checks, no ROS graph (005-R19, R23, R34).
- `test/test_nav_graph.py`, `test/test_nav_timeout.py`: live graph with real Nav2, real `map_server` and
  `test/fake_robot.py` (odometry, TF, empty scan); goal reached, cancel silences `mux/nav`, the `Timeout`
  decorator aborts a long goal. Domains come from the vacuum_bringup range 100 to 129 (`graph_support.domain_for(20)` and `(21)`).
- `test/test_nav_sim_live.py`: the same against CoppeliaSim, `VACUUM_SIM_LIVE=1`, run by the sim-operator only.

## Specs and requirements

001 (skeleton: R01 to R13), 003-R05 (`map_tf`), 005 (R19, R23, R28, R29, R33 to R39: Nav2, sequencer, node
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
| `map_source:=slam` | launch fails by design (placeholder) | use `static` |
