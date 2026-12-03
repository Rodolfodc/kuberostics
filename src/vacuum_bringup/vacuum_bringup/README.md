# vacuum_bringup (inner Python package)

Importable code of `vacuum_bringup`: the lifecycle sequencer, the dock wiring and two pure helpers for the Nav2 overlays.

## What it does

The launch files import these modules. `manager_sequencer.py` holds the sequencing rules with no ROS imports;
`sequencer_node.py` maps them to the Nav2 manager services. `slowdown.py` and `costmap_radius.py` only compute and
return new data; `launch/nav.launch.py` decides what to write. `dock_wiring.py` turns the dock decision into launch Substitutions.

## Layout

| File | Role | Main classes/functions | Pure or glue |
|---|---|---|---|
| `__init__.py` | empty | -- | -- |
| `manager_sequencer.py` | ordered start, failure rules, ordered shutdown, stop_guard-lost rule, metrics | `ManagerSequencer` (`run_startup`, `run_shutdown`, `on_stop_guard_lost`, `request_abort`), `GuardWatch`, `default_specs`, `deactivation_result`, enums `Action`, `Outcome`, `Role`, `State`, `Severity`, `MANAGER_ROLES` | pure Python; clock, `call`, `wait_active`, `log`, `notify` injected |
| `sequencer_node.py` | `lifecycle_sequencer` executable; one worker thread runs the sequence, SIGINT/SIGTERM trigger the shutdown | `SequencerNode`, `main` | ROS glue (plain node) |
| `dock_wiring.py` | dock strategy and beacon as Substitutions and node actions | `decision` (cached per argument set), `ia368ii_remaps`, `ManagerNames`, `DockGoalEnabled`, `StartDocked`, `strategy_actions`, `beacon_actions` | launch glue; logic lives in `vacuum_dock.launch_support` |
| `slowdown.py` | scale wall-clock timeouts of Nav2 params and BT | `parse_factor`, `scale_nav_params`, `scale_bt_xml`, `scaled_keys`, `count_bt_timeouts` | pure Python |
| `costmap_radius.py` | `robot_radius` of the local and global costmap | `parse_radius`, `set_robot_radius`, `costmaps_with_radius` | pure Python |
| `dummy_lifecycle_node.py` | test helper; prints monotonic time of deactivate and shutdown; `fail_on_activate` | `DummyLifecycleNode` | ROS glue, tests only |

## How it works

States of `ManagerSequencer` (005-R36):

| From | Event | To |
|---|---|---|
| `NOT_STARTED` | `run_startup` begins core | `STARTING_CORE` |
| `STARTING_CORE` | core active | `STARTING_NAV` (or `ALL_ACTIVE` when no nav) |
| `STARTING_CORE` | core fails or times out | `FAILED_CORE`; nav and optional not started |
| `STARTING_NAV` | nav fails | `DEGRADED_NAV` (manager reset, nodes deactivated one by one), optional still tried |
| `STARTING_OPTIONAL` | optional fails | `DEGRADED_OPTIONAL`; nothing else touched |
| `ALL_ACTIVE`, `DEGRADED_NAV`, `DEGRADED_OPTIONAL` | `stop_guard` lost | nav paused, ERROR `STOP_GUARD_LOST`, `DEGRADED_NAV` |
| any | `run_shutdown` | `SHUTTING_DOWN`, reverse order, each step gets an equal share of the remaining budget |

A listed manager that reports no nodes is skipped (`SKIPPED`). `GuardWatch` needs two unreachable samples in a row
(spaced by about a poll period) before it reports a loss. Nothing in the pure class sleeps.

## ROS interface of `lifecycle_sequencer`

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

Failure rules (005-R36) beyond the state table: a nav failure resets the manager and then deactivates every node it left active one by one (WARN `NAV_UNAVAILABLE`); an optional failure gives WARN `OPTIONAL_UNAVAILABLE`; `stop_guard` loss is confirmed with `get_state` on every transition event and every poll (a volatile event can be missed) and gives ERROR `STOP_GUARD_LOST`. Shutdown runs in reverse order of the managers started; one failing stop does not prevent the next; `stop_guard` goes down last (005-R37).

Use: `ros2 launch vacuum_bringup skeleton.launch.py with_sequencer:=true` (default false: `lifecycle_manager_core` autostarts alone). The launch then adds the sequencer, `lifecycle_manager_nav` with `nav:=true`, and `lifecycle_manager_optional` with `cloud:=true` (node `cloud_sync`); every manager gets `autostart: false`. `sequencer_nodes()` has four `lifecycle_sequencer` actions, one per (nav, cloud) combination.

## How to add a manager

1. Add its name and role to `MANAGER_ROLES` in `manager_sequencer.py` (a new kind of failure rule goes in `ManagerSequencer._on_failure`, with its test).
2. Create `config/lifecycle_<x>.yaml` (`autostart: false`, `bond_timeout: 0.0`, `node_names`).
3. Add it to `managers` in `config/lifecycle_sequencer.yaml`, to `sequencer_nodes()`, to `config/node_classification.yaml` and to `docs/lifecycle-managers.md` (architect).
4. Add a line to `MANAGER_CONFIGS` in `test/test_node_classification.py`.

## Tests

| File | What it covers | Requirements |
|---|---|---|
| `../test/test_manager_sequencer.py` | the pure core with a simulated clock | D-26; 005-R35 to R37 |
| `../test/test_slowdown.py`, `test_robot_radius.py` | the two helpers | 005-R19, R34; 011-R01, R06 |
| `../test/test_dock_wiring.py` | `dock_wiring.py` | 012-R20 to R25, R34, R71 |
| `../test/test_sequencer_graph.py` | node plus real Nav2 managers | 005-R35 to R38 |

Run: `cd src/vacuum_bringup && python3 -m pytest test/test_manager_sequencer.py` (no ROS needed, from the package README).

## Specs and requirements

005-R35 to R39, 011-R06, 012-R20 to R25, R34, R71; D-18, D-26.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| New manager | `default_specs` rejects unknown names | add it to `MANAGER_ROLES` (see "How to add a manager" above) |
| Jazzy Nav2 manager | PAUSE or RESET aborts at the first node that cannot transition | `Action.DEACTIVATE_NODES` deactivates the rest one by one |
| Blocking service call in an executor callback | deadlock | calls stay on the worker thread |
