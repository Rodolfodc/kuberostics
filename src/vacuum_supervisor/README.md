# vacuum_supervisor

The `supervisor` LifecycleNode: a hierarchical state machine that turns the orchestrator mode into a submode and
drives the coverage, exploration, escape and docking actions.

## What it does

Chain: IA368II `behaviour_server` (publishes the mode every 0.2 s) -> **supervisor** -> actions `CoverRoom`,
`Explore`, `Escape` (and `DockRobot`/`UndockRobot` when enabled) on `coverage_server`, `exploration_server`,
`escape_server` -> `twist_mux` -> `/myRobot/cmd_vel`. It also reads `StuckEvent`, the battery and the latched
`explored` flag, publishes the submode, the stop lock (`mux/lock_stop`) and notifications. It never publishes motion.
Everything runs on the robot. All decisions are in the pure `SubmodeMachine`; the node only executes its `Effect`s.

## Layout

| Path | Role | Main classes/functions | Pure / glue |
|---|---|---|---|
| `package.xml`, `setup.py`, `setup.cfg`, `resource/vacuum_supervisor` | ament_python package; one console script `supervisor` -> `supervisor_node:main`; `resource/` is the ament index marker | | build files |
| `vacuum_supervisor/` | the Python package, see its README | | |
| `test/` | pytest tests, see its README | | |

There is no `config/` or `launch/` here: the node is started and parameterised by `vacuum_bringup`
(`skeleton.launch.py`, which scales the wall-clock timeouts with `sim_slowdown` through `vacuum_supervisor.slowdown`).

## ROS interface

Node `supervisor` (LifecycleNode, configured and activated by `lifecycle_manager_core`). Contract:
`specs/000-system/contracts/topics.yaml`.

| Name | Type | Direction | Purpose |
|---|---|---|---|
| `mode_topic` (`/myRobot/behaviour/mode`) | `std_msgs/String` | subscribe | orchestrator mode |
| `/myRobot/battery_state` | `sensor_msgs/BatteryState` | subscribe | battery rule |
| `/myRobot/stuck` | `vacuum_interfaces/StuckEvent` | subscribe | starts an escape |
| `/myRobot/map/explored` | `std_msgs/Bool` (latched) | subscribe | recorded only |
| `/myRobot/behaviour/submode` | `vacuum_interfaces/Submode` | publish | current submode |
| `/myRobot/mux/lock_stop` | `std_msgs/Bool` | publish | stop lock |
| `/myRobot/notifications` | `vacuum_interfaces/Notification` | publish | ESCAPE_FAILED, DOCK_*, COVERAGE_* ... |
| `/myRobot/telemetry/supervisor` | `diagnostic_msgs/DiagnosticArray` | publish | machine metrics |
| `/myRobot/supervisor/reset` | `std_srvs/Trigger` | service server | releases the stop lock |
| `cover_room_action` (`/myRobot/cover_room`) | `CoverRoom` | action client | coverage |
| `escape_action` (`/myRobot/escape`) | `Escape` | action client | escape |
| `explore_action` (`/myRobot/explore`) | `Explore` | action client | exploration |
| `dock_action`, `undock_action` (`/myRobot/dock`, `/myRobot/undock`) | `nav2_msgs` `DockRobot`, `UndockRobot` | action client | spec 012 |
| `start_stop_service` (`/myRobot/start_stop`) | IA368II `StartStop` | service client | asks AUTODOCKING; imported only if `myrobot_interfaces` is installed |
| `nav_action` + `/_action/cancel_goal` (`/navigate_to_pose`) | `action_msgs/CancelGoal` | service client | watchdog cancel-all |

| Parameter | Default | Meaning |
|---|---|---|
| `escape_timeout_s` | 20.0 | bound of the whole Escape goal (001-R09) |
| `escape_server_wait_s` | 2.0 | wait for an undiscovered escape server |
| `publish_rate_hz` / `telemetry_rate_hz` | 5.0 / 1.0 | submode+lock republication / diagnostics |
| `dock_after_coverage` | true | dock-when-idle rule |
| `dock_request_timeout_s` / `dock_retry_period_s` | 30.0 / 30.0 | wait after attempts 1 to 3 / later |
| `dock_command` | "stop" | `StartStop` command that yields AUTODOCKING |
| `battery_dock_threshold` | 0.5 | fraction 0..1; 0 disables the battery rule |
| `explore_on_start` | false | enables EXPLORING rows (003-R14) |
| `feedback_stale_s` / `nav_cancel_s` | 2.5 / 1.0 | watchdog stale window / cancel delivery window (005-R34) |
| `dock_goal_enabled` | false | DOCKING rows (set by the launch from the strategy manifest) |
| `dock_id` | "home_dock" | dock id of the goals |
| `dock_max_attempts`, `undock_max_attempts` | 2, 2 | goal attempts |
| `dock_retry_delay_s`, `undock_retry_delay_s` | 3.0, 3.0 | delay between attempts |
| `dock_feedback_stale_s`, `dock_server_wait_s`, `undock_timeout_s` | 10.0, 10.0, 60.0 | wall-clock bounds of the dock goals |
| `start_docked` | false | robot starts docked |

## How it works

Main transitions of `SubmodeMachine` (dock rows and battery rule omitted):

| From | Event | To (effects) |
|---|---|---|
| NONE | mode CLEANING, no lock, not `coverage_blocked` | COVERING (`send_cover_room`), or EXPLORING if `explore_on_start` and not explored (001-R06, 003-R14) |
| COVERING / EXPLORING | StuckEvent | ESCAPING (`cancel_actions`, `send_escape`; 001-R07) |
| ESCAPING | escape success | previous submode, goal resent (001-R08) |
| ESCAPING | escape failure or `escape_timeout_s` | ESCAPE_FAILED (`lock_stop` true, ERROR notification; 001-R09) |
| EXPLORING | Explore result or loss | COVERING (partial map if failed) |
| COVERING | CoverRoom result | NONE, then request AUTODOCKING (005-R30) |
| any active | mode not CLEANING/AUTODOCKING | NONE, `cancel_actions` (001-R05) |
| ESCAPE_FAILED | reset service | NONE, `lock_stop` false (001-R22) |

- The stop lock is independent of the submode and survives deactivate/cleanup (machine created once in `__init__`).
- Dock-when-idle: once per idle episode (`coverage_blocked`), request retried forever; ERROR `DOCK_REQUEST_FAILED`
  every 3 unanswered requests; INFO `DOCK_REQUEST_OK` when the mode becomes AUTODOCKING. The battery rule uses the
  same path and is re-armed above threshold + 0.05 or after a docking cycle.
- With `dock_goal_enabled`, `DockRows` send `DockRobot`/`UndockRobot` goals (submode DOCKING, undock first when
  docked). The supervisor never changes the orchestrator mode.
- Watchdog (005-R34): `cover_room`/`explore` silent for `feedback_stale_s` or server not ready -> cancel all
  `/navigate_to_pose` goals within `nav_cancel_s`, before any log call.
- Logic returns `Effect(kind, value)`; `_execute` maps kinds to ROS calls; sequence numbers drop stale callbacks.

## Tests

See `test/README.md`. Run both distros with `scripts/test-docker.sh` (or `scripts/test-docker.sh lyrical`).

## Specs and requirements

001 (skeleton: R05 to R09, R22), 003 (exploration rows: R14, R31, R32), 005 (R30 docking, R34 watchdog),
012 (docking rows), D-01, D-18 to D-20, D-39.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `nav2_msgs` missing | node does not import | keep it as `exec_depend` (Jazzy and Lyrical) |
| `myrobot_interfaces` not installed | default docking request unavailable (warning logged) | install it or inject `dock_requester` |
| Battery value above 1.0 | read as percent; exactly 1.0 is 100 % (`battery_fraction`) | publish a fraction |
| Mode republished every 0.2 s | same mode must not restart goals | keep `on_mode` idempotent |
| Stop lock set | no motion only because `stop_guard` feeds zero Twist (D-22) | never publish motion from here |
| `RCLError` import | public path absent on Jazzy | keep `rclpy._rclpy_pybind11` |
