# vacuum_dock/test

pytest suite of the docking package. Pure tests run without ROS; node, launch and conformance tests need an installed package and ROS (no simulator).

## What it does

Verifies the pure `core/` classes, the launch helpers, the supervisor DOCKING wiring against fake servers, and the conformance suite for `stub` and `opennav`.

## Layout

| File | Covers | Requirements cited | Kind |
|---|---|---|---|
| `conftest.py` | puts sibling source packages (`vacuum_dock`, `vacuum_sim_bridge`, `vacuum_grid`) on `sys.path` so pure tests run from a plain checkout | | support |
| `test_strategy.py` | manifests, discovery, `decide_launch` | 012-R20 to R22, R70, R71, D-45 | pure |
| `test_dock_config.py` | generated `opennav_docking` parameters, `sim_slowdown` scaling | 012-R09, R11, R24, R25, R63, D-13 | pure |
| `test_beacon_pose.py`, `test_detection_policy.py` | beam to pose, publish policy | 012-R30 to R33 (pose: R31, R32; policy: R30, R33) | pure |
| `test_dock_monitor_core.py`, `test_dependency_watch.py` | telemetry, named dependency errors | 012-R72, R75 to R77 (monitor core: R72, R75 to R77; watch: R76, R77) | pure |
| `test_site_check.py` | `check_dock_site` | 012-R41 | pure |
| `test_dock_world.py`, `test_dock_world_thread.py` | fake world; TF keeps publishing while the checker blocks | 012-R10, R12, R15, R16, R31, R35, R73 | pure / ROS |
| `test_estimator_executor.py` | `dock_pose_estimator` publishes at `rate_hz` with the chosen executor | 012-R30 | ROS |
| `test_launch_support.py` | launch helpers and `dock.launch.py` | 012-R20, R23, R24, R26, R71 | ROS |
| `test_strategy_report.py` | readable report of `dock_strategy_check` | 012-R70, R73, R78 (C24) | pure |
| `test_dock_conformance.py` | the conformance rows against `stub` and `opennav` | 012-R09, R11, R12, R15, R74, R78 | ROS |
| `test_supervisor_docking_node.py` | supervisor DOCKING wiring against fake `DockRobot`/`UndockRobot`/cover servers | 012-R50, R53, R55, R58, R59, R63, R75 (C21) | ROS |

## Conformance rows

The rows are produced by `vacuum_dock/conformance.py` and `checks_*.py` and run by `test_dock_conformance.py` (the stub passes C01 to C05, C10, C11, C13b, C14, C20, C26; `opennav` runs all of them below except C18 and C25).

| Row | Requirement | Row | Requirement |
|---|---|---|---|
| C01 | 012-R01, R13 | C10b | 012-R63 |
| C02 | 012-R01 | C11 | 012-R10 |
| C03 | 012-R02 | C12 | 012-R11 |
| C04 | 012-R03 | C13, C13b | 012-R12 |
| C05 | 012-R04 | C13a | 012-R63 |
| C06 | 012-R05 | C14 | 012-R14 |
| C07 | 012-R06 | C17 | 012-R25, Art. X.3, D-13 |
| C08 | 012-R07 | C18 | 012-R70 (`strategy_check`, no test file) |
| C09 | 012-R08 | C20 | 012-R72, R77 |
| C10 | 012-R09 | C21 | 012-R75 |
| C22 | 012-R76, R70 | C23 | 012-R77 |
| C26 | 012-R73, Art. I | | |

## How to run

`scripts/test-docker.sh [jazzy|lyrical]` runs the whole package in the distro containers. One file: `python3 -m pytest test/<file>` from `src/vacuum_dock` (not verified here for the ROS-dependent files).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `test_supervisor_docking_node.py` here | supervisor tests have no free ROS domain left | keep it in this package |
| Conformance tests | start subprocesses, slow | none; no flaky test is recorded in the repo for this package |
