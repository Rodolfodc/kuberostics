# vacuum_dock (spec 012)

Docking as a pluggable strategy behind the Nav2 action pair `/myRobot/dock` (`DockRobot`) and `/myRobot/undock`
(`UndockRobot`).

| Piece | What it is |
|---|---|
| `strategies/<name>.yaml` | manifest of a strategy: nodes, manager (`nav` or `core`), timeouts scaled by `sim_slowdown`. Built in: `opennav` (default), `stub`, `ia368ii` (no nodes, the legacy baseline) |
| `core/strategy.py` | `available_strategies`, `resolve_strategy`, `decide_launch` (the D-45 rules), `StrategyError` |
| `core/dock_config.py` | `docking_server` parameters generated from the robot profile `dock.*` block |
| `core/beacon_pose.py`, `core/detection_policy.py` | course beacon (range, bearing) to the docked base pose in `map`; what `dock_pose_estimator` publishes |
| `core/monitor_core.py`, `core/dependency_watch.py` | telemetry of any strategy from the action status, feedback and result; named errors for a missing dependency |
| `core/site_check.py` | `check_dock_site` on a saved map (012-R41) |
| `dock_pose_estimator`, `dock_monitor`, `dock_stub` | lifecycle nodes (thin glue over the pure classes) |
| `dock_strategy_check <name>` | conformance checks with one PASS/FAIL line each (012-R73, R78) |
| `launch/dock.launch.py` | one strategy alone with its manager |

Select a strategy with `dock_strategy:=<name>` on `skeleton.launch.py` or `dock.launch.py`. Adding one: write the package,
a manifest, declare new topics in `topics.yaml`, run `ros2 run vacuum_dock dock_strategy_check <name>`.

Conformance runs (`dock_strategy_check`, `test/test_dock_conformance.py`):

| Strategy | World | Rows run |
|---|---|---|
| `stub` | fake beacon | C01 to C05, C10, C11, C13b, C14, C20, C26 |
| `opennav` | stock server in `core/dock_world.py` (kinematic robot, beacon, battery, empty costmap) with `fake_nav.py` as `NavigateToPose` | C01 to C14, C17, C20 to C23, C26 |

Known finding of the stock server (`conformance.KNOWN_STOCK_FINDINGS`, reported as FAIL): deactivating it during the
staging phase does not cancel its `NavigateToPose` goal (012-R05, C06); cancelling the dock goal does.

`use_battery_status` is `false` in `config/opennav_docking.yaml`: with `true` the stock server ends the approach as soon
as the battery reads charging, which IA368II does about 0.4 m before contact (observed in the fake world: success 0.40 m
short of the dock). This differs from the text of 012-R16 and needs a spec amendment.

Not implemented yet: the rows listed by `conformance.NOT_IMPLEMENTED` (printed as SKIP, never as passed).
