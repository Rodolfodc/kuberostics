# vacuum_dock (Python package)

The importable code of the docking strategy package: lifecycle nodes, launch helpers and the conformance tooling. Pure logic is in `core/`.

## What it does

- Runs on the robot: `dock_pose_estimator_node`, `dock_monitor_node`, `dock_stub_node`, `dependency_probe`, `node_support`, `launch_support`.
- Test tooling only: `conformance` and the `checks_*`, `check_graph`, `check_result`, `dock_world_adapter`, `fake_nav` modules, driven by `dock_strategy_check`.
- Nodes are thin `LifecycleNode`s; decisions live in `core/`.

## Layout

| File | Role | Main classes/functions | Kind |
|---|---|---|---|
| `core/` | pure logic | see `core/README.md` | pure |
| `dock_pose_estimator_node.py` | beam to `/myRobot/dock/detected_pose` at `rate_hz`, telemetry | `DockPoseEstimatorNode`, `yaw_of` | ROS glue |
| `dock_monitor_node.py` | telemetry of any strategy from action status, feedback, result | `DockMonitorNode` | ROS glue |
| `dock_stub_node.py` | the stub strategy: `docking_server` without motion | `DockStubNode` | ROS glue |
| `dependency_probe.py` | sees dock server, beacon, TF, odometry; feeds `DependencyWatch` | `DependencyProbe` | ROS glue |
| `node_support.py` | `QOS_IA368II` (reliable, volatile, depth 1), `spin`, `diagnostic` | | ROS glue |
| `launch_support.py` | decision, strategy nodes with remaps, manager node lists, generated parameter file; imports `launch_ros` lazily | `decide`, `strategy_nodes`, `manager_groups`, `write_server_params`, `package_exists` | launch helper |
| `strategy_check.py` | entry point `dock_strategy_check`; report and exit code | `main`, `report` | test tooling |
| `conformance.py` | harness (starts the strategy as a subprocess), row selection, `NOT_IMPLEMENTED`, `KNOWN_STOCK_FINDINGS` | `Harness`, `run_checks` | test tooling |
| `checks_interface.py`, `checks_bounds.py`, `checks_staging.py`, `checks_errors.py`, `checks_contract.py` | conformance rows: `checks_interface` C01, C03, C04, C14, C17; `checks_bounds` C08, C09, C10b, C11, C13b; `checks_staging` C06, C07; `checks_errors` C21 to C23; `checks_contract` C26 (C02, C05, C10, C11, C12, C13, C13a, C13b, C20 are in `conformance.py`) | one function per row | test tooling |
| `check_graph.py`, `check_result.py` | graph helpers (transitions, parameters, goals); the `CheckResult` record | `Goal`, `CheckResult` | test tooling |
| `dock_world_adapter.py`, `fake_nav.py` | fake world and fake `NavigateToPose` on their own nodes/threads | `DockWorldAdapter`, `FakeNavigateToPose` | test tooling |

## How it works

- `node_support.spin` uses a `MultiThreadedExecutor` by default; `dock_pose_estimator` passes a single-threaded one because its high-rate subscriptions (TF, beacon) cost too much CPU otherwise.
- `launch_support.strategy_nodes` builds each node of a manifest, adding `DOCKING_REMAPS`, the profile parameters (`uses_profile`) and `signal_timeout_s` scaled by `sim_slowdown`.
- `dock_world_adapter` publishes TF, `/myrobot/odom`, the beacon and battery state, and moves on the `Twist` of `/myRobot/mux/docking`; it also stands in for the Nav2 local costmap the stock server reads.

## Tests

Covered by `../test/` (see its README).

## Specs and requirements

012-R20 to R26, R30 to R33, R70 to R78 mainly.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Executor choice | a multi-threaded executor with high-rate subscriptions costs CPU | pass `SingleThreadedExecutor` to `spin` for such nodes |
| Conformance run | needs its own ROS domain and subprocess launch, slowest tests | run through `scripts/test-docker.sh` |
