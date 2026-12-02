# vacuum_safety tests

## What it does

Checks the stop guard logic, the node wiring and a clean shutdown. No simulator.

## Layout

| File | What it covers | Requirement IDs | Pure or ROS |
|---|---|---|---|
| `conftest.py` | random `ROS_DOMAIN_ID` per test in 40-69, LOCALHOST discovery | Art. X | fixture |
| `test_stop_guard_core.py` | `StopGuard`: no command when released, zero command when locked, latching | 001-R10, 001-R19, D-22 | pure |
| `test_stop_guard_node.py` | lifecycle node publishes zero `Twist` on `mux/stop` while locked (in-process rclpy, skipped without rclpy) | 001-R19 | rclpy |
| `test_stop_guard_shutdown.py` | real `main()` in a subprocess exits cleanly on SIGINT while active (locked or not) | 001-R19 | subprocess |

## Running

`scripts/test-docker.sh` (both distros) or `scripts/test-docker.sh lyrical`. Single test: not verified here.

## Specs and requirements

001-R10, 001-R19, D-22.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Shutdown test under load | was flaky before `main()` was hardened | keep the signal handling in `main()` |
