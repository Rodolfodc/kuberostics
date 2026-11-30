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

Conformance runs (`dock_strategy_check`, `test/test_dock_conformance.py`):

| Strategy | World | Rows run |
|---|---|---|
| `stub` | fake beacon | C02, C05, C10, C11, C13b, C20 |
| `opennav` | stock server in `core/dock_world.py` (kinematic robot, beacon, battery, empty costmap), no Nav2 staging | C02, C05, C10, C12, C13, C20, C28 |

`use_battery_status` is `false` in `config/opennav_docking.yaml`: with `true` the stock server ends the approach as soon
as the battery reads charging, which IA368II does about 0.4 m before contact (observed in the fake world: success 0.40 m
short of the dock). This differs from the text of 012-R16 and needs a spec amendment.

Not implemented yet: the fake `NavigateToPose` and the rows that need it, lifecycle control or log capture
(`conformance.NOT_IMPLEMENTED` lists them; the check prints them as SKIP, never as passed), and C01, C03, C04, C06 to
C09, C11, C13b, C14 against the stock server (T1206, T1216). The topic declaration check of 012-R73
(`strategy_check.declaration_results`) is unit tested but not yet called by `dock_strategy_check`.
