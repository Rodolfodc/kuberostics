# vacuum_supervisor (Python package)

Pure state logic plus the thin ROS node of the supervisor. See `../README.md` for the ROS interface.

## What it does

`submode_machine.py` decides, `supervisor_node.py` executes. Other modules are helpers: docking rows, watchdog
toolbox classes and the slow-simulator timeout scaling. Everything runs on the robot.

## Layout

| File | Role | Main classes/functions | Pure / glue |
|---|---|---|---|
| `__init__.py` | empty | | |
| `submode_machine.py` | submode transition table, stop lock, dock-when-idle and battery rules, metrics `snapshot()` | `SubmodeMachine`, `Effect`, `battery_fraction`; submode constants | pure |
| `dock_rows.py` | DOCKING rows of spec 012 composed into the machine: docked flag, attempts, retries, error names | `DockRows`, `dock_error_name`, `silence_expected`, `undock_server_limit` | pure |
| `feedback_watchdog.py` | stale-feedback detection and bounded cancel retry (005-R34); caller passes `now` | `FeedbackWatchdog`, `CancelWindow` | pure |
| `slowdown.py` | scales wall-clock timeouts by `sim_slowdown` (>= 1.0) | `parse_factor`, `scaled_timeout_params`, `scaled_dock_params`, `ESCAPE_TIMEOUT_S` | pure |
| `dock_goals.py` | action clients for `DockRobot`/`UndockRobot`, goal sequence numbers, wall-clock bounds | `DockGoals` | ROS glue (helper of the node) |
| `supervisor_node.py` | the `supervisor` LifecycleNode, executes `Effect`s, timers, telemetry, `main()` | `SupervisorNode`, `main` | ROS glue |

## How it works

- Add a transition in `SubmodeMachine` (or `DockRows`) returning `Effect`s; add a branch in
  `SupervisorNode._execute` only if you create a new effect kind (kinds: `cancel_actions`, `send_cover_room`,
  `send_explore`, `send_escape`, `lock_stop`, `notify`, `request_dock`, `start_dock_timer`, `cancel_dock_timer`,
  and the dock kinds routed to `DockGoals`).
- The machine takes an injected logger and clock (`clock`, default `time.monotonic`), so tests need no ROS.
- `slowdown.py` lists, in its docstring, which timeouts are deliberately not scaled and why.

## Tests

Pure modules are covered by `test_submode_machine*.py`, `test_docking_rows.py`, `test_feedback_watchdog.py`,
`test_supervisor_slowdown.py`; the node by the `test_supervisor_*.py` files (see `../test/README.md`).

## Specs and requirements

001-R05 to R09, R22; 003-R14, R31, R32; 005-R30, R34; 012-R50 to R59.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Node logger called before cancelling Nav2 goals | can block longer than the budget (005-R34) | cancel first, log after |
| `reset()` with the lock off | ignored, no effects | nothing |
