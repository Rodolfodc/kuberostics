# vacuum_dock (spec 012)

Docking as a pluggable strategy behind the Nav2 action pair `/myRobot/dock` (`DockRobot`) and `/myRobot/undock`
(`UndockRobot`).

| Piece | What it is |
|---|---|
| `strategies/<name>.yaml` | manifest of a strategy: nodes, manager (`nav` or `core`), timeouts scaled by `sim_slowdown`. Built in: `opennav` (default), `stub`, `ia368ii` (no nodes, the legacy baseline) |
| `core/strategy.py` | `available_strategies`, `resolve_strategy`, `decide_launch` (the D-45 rules), `StrategyError` |
| `core/dock_config.py` | `docking_server` parameters generated from the robot profile `dock.*` block |
| `core/beacon_pose.py`, `core/detection_policy.py` | course beacon (range, bearing) to the docked base pose in `map`; what `dock_pose_estimator` publishes |
| `core/monitor_core.py` | telemetry of any strategy from the action status and feedback |
| `core/site_check.py` | `check_dock_site` on a saved map (012-R41) |
| `dock_pose_estimator`, `dock_monitor`, `dock_stub` | lifecycle nodes (thin glue over the pure classes) |
| `dock_strategy_check <name>` | conformance checks with one PASS/FAIL line each (012-R73, R78) |
| `launch/dock.launch.py` | one strategy alone with its manager |

Select a strategy with `dock_strategy:=<name>` on `skeleton.launch.py` or `dock.launch.py`. Adding one: write the package,
a manifest, declare new topics in `topics.yaml`, run `ros2 run vacuum_dock dock_strategy_check <name>`.

Not implemented yet: the fake kinematic world and Nav2 for the conformance rows C03, C06 to C09, C12, C13, C21 to C25
(`conformance.NOT_IMPLEMENTED` lists them; the check prints them as SKIP, never as passed) and the `opennav` run of the
suite (T1206, T1216).
