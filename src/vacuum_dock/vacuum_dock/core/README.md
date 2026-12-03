# vacuum_dock/core

Pure-Python logic of docking: no ROS imports, injected loggers and clocks, tested with pytest. Toolbox classes (D-19): they compute and return; the node decides what to do.

## What it does

- Used by the nodes of `vacuum_dock` and by the launch files. Only `dock_world.py` is test tooling (fake kinematic world for the conformance runs).
- Depends on `vacuum_sim_bridge.dock_profile.DockProfile` (the `dock.*` block of the robot profile) and, for `site_check`, on `vacuum_grid`.

## Layout

| File | Role | Main classes/functions | Kind |
|---|---|---|---|
| `strategy.py` | manifest loading, discovery, launch decision (D-45) | `Manifest`, `NodeSpec`, `available_strategies`, `resolve_strategy`, `load_manifest`, `decide_launch`, `StrategyError` | pure |
| `dock_config.py` | `docking_server` parameters from the profile; timeout scaling | `opennav_params`, `scale_timeouts`, `check_slowdown`, `merge`, `server_parameters` | pure |
| `beacon_pose.py` | beacon (strength, angle) plus robot pose to docked base pose in `map` | `BeaconPoseEstimator` | pure |
| `detection_policy.py` | what `dock_pose_estimator` publishes each tick | `DetectionPolicy`, `POLICIES` | pure |
| `monitor_core.py` | telemetry from goal status, feedback, result, dependency errors | `DockMonitorCore` | pure |
| `dependency_watch.py` | which dependency is missing, named code and text (012-R76) | `Dependency`, `DependencyError`, `DependencyWatch` | pure |
| `site_check.py` | staging pose and corridor free, dock on occupied/unknown cell on a saved map (012-R41) | `check_dock_site` | pure (numpy) |
| `dock_world.py` | kinematic robot, beam, early charging flip of IA368II | `DockWorld` | pure, test tooling |

## How it works

- `decide_launch`: implicit default falls back to `ia368ii`; an explicit strategy raises `StrategyError` (see the package README).
- `DetectionPolicy.decide`: fresh beam (younger than `signal_timeout_s`, strength > 0) gives the estimate, else the `prior` pose or nothing (`silent`).
- `DockMonitorCore`: the status topic has no error code, so an aborted goal stays `GOAL_ABORTED` until `on_result` names the code from the result service.
- `DependencyWatch`: logs each loss and each return once; `missing` returns the first missing dependency in declaration order.
- `DockWorld.beam` returns (0.0, 0.0) outside the wedge or range; `step`/`command` take time from the caller.

## Tests

`../../test/` : `test_strategy.py`, `test_dock_config.py`, `test_beacon_pose.py`, `test_detection_policy.py`, `test_dock_monitor_core.py`, `test_dependency_watch.py`, `test_site_check.py`, `test_dock_world.py`.

## Specs and requirements

012-R20 to R25, R30 to R33, R41, R70 to R77; D-37, D-40, D-41, D-45.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `scale_timeouts` with dotted names | nested keys are scaled in a copy | use names like `controller.transform_tolerance` |
| Aborted goal without result read | status stays `GOAL_ABORTED`, no named code | call `DockMonitorCore.on_result` |
