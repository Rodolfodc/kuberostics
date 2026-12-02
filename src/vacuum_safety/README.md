# vacuum_safety

The `stop_guard` LifecycleNode: while the stop lock is on it publishes a zero `Twist` so the robot really stops (D-22).

## What it does

`twist_mux` publishes nothing while a lock is active, so the wheel bridge would keep the last command. `stop_guard`
reads `/myRobot/mux/lock_stop` (published by the supervisor) and, while it is true, feeds a zero `Twist` into the
`/myRobot/mux/stop` input (priority 250, above the lock at 200 and the driving inputs). Runs on the robot. It is an
actuator in the Art. III sense: it publishes only to its own mux input. Details: `docs/stop-guard.md`.

## Layout

| Path | Role | Main classes/functions | Pure / glue |
|---|---|---|---|
| `package.xml`, `setup.py`, `setup.cfg`, `resource/vacuum_safety` | ament_python package; console script `stop_guard` -> `stop_guard_node:main` | | build files |
| `vacuum_safety/` | Python package, see its README | | |
| `test/` | pytest tests, see its README | | |

No `config/` or `launch/`: started by `vacuum_bringup`.

## ROS interface

Node `stop_guard` (LifecycleNode, under `lifecycle_manager_core`).

| Name | Type | Direction | Purpose |
|---|---|---|---|
| `/myRobot/mux/lock_stop` | `std_msgs/Bool` (QoS ia368ii) | subscribe | stop lock |
| `/myRobot/mux/stop` | `geometry_msgs/Twist` (unstamped) | publish | zero velocity while locked |
| `/myRobot/telemetry/stop_guard` | `diagnostic_msgs/DiagnosticArray` | publish | lock state, counters |

| Parameter | Default | Meaning |
|---|---|---|
| `publish_rate_hz` | 10.0 | zero-command rate; must stay well above 1 / timeout of the `stop` mux input (0.5 s) |
| `telemetry_rate_hz` | 1.0 | diagnostics rate |

## How it works

- `StopGuard.on_lock(bool)` latches the lock; `command()` returns `(0.0, 0.0)` while locked, else `None`. The node
  ticks at `publish_rate_hz` and publishes an all-zero `Twist` when `command()` is not `None`.
- The lock is latched: if its publisher goes silent the robot stays stopped (the topic is VOLATILE, so a guard
  started after the lock was sent does not see it until it is republished; the supervisor republishes at 5 Hz).
- `main()` handles SIGINT/SIGTERM itself (flag, then ordered shutdown) because rclpy's handler invalidated the
  context at arbitrary points and printed tracebacks under load.

## Tests

See `test/README.md`; run with `scripts/test-docker.sh`.

## Specs and requirements

001-R10, 001-R19, D-22 (also D-03, Art. VI).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Publishing a stamped Twist | mux input type mismatch | keep unstamped `Twist` (D-13) |
| `publish_rate_hz` lowered below ~2 Hz | the `stop` input times out (0.5 s) and the lock goes silent | keep 10 Hz |
| Publish after SIGINT | `RCLError` | `_publish_unless_shutdown` swallows it only when `rclpy.ok()` is false |
