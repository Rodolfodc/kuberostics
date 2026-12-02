# vacuum_supervisor tests

pytest tests of the supervisor. Pure-logic files need no ROS; node files run `SupervisorNode` in-process with rclpy
(skipped without it) and fake servers.

## What it does

Verifies the transition table, docking rows, watchdog and node wiring. No simulator, no launch file.

## Layout

| File | Role | Pure or ROS |
|---|---|---|
| `conftest.py` | per-test random `ROS_DOMAIN_ID` in 70-99 with LOCALHOST discovery (Art. X isolation) | fixture |
| `test_submode_machine.py` | transition table rows (001-R05 to R09, 005-R30) | pure |
| `test_submode_machine_exploring.py` | EXPLORING rows (003-R14, R32, 005-R30) | pure |
| `test_battery_dock.py` | battery dock threshold (005-R30) | pure |
| `test_dock_when_idle.py`, `test_dock_retry.py` | dock-when-idle and indefinite retry (005-R30) | pure |
| `test_docking_rows.py` | spec 012 DOCKING rows (012-R50 to R59, R63, R79) | pure |
| `test_dock_goals_bounds.py` | `DockGoals` bounds with fake node and clients (012-R55) | fake, no graph |
| `test_feedback_watchdog.py` | `FeedbackWatchdog`, `CancelWindow` (005-R34, 003-R31) | pure |
| `test_supervisor_slowdown.py` | `sim_slowdown` scaling (001-R09) | pure |
| `test_supervisor_node.py` | node wiring against stub servers (001-R05 to R09) | rclpy |
| `test_supervisor_escape_race.py` | undiscovered escape server is not an instant failure (001-R09) | rclpy |
| `test_supervisor_dock_rows.py` | cover result -> notification, dock request, timer (005-R30) | rclpy |
| `test_supervisor_watchdog.py` | killed `cover_room` server: no Nav2 velocity within 4.0 s (005-R34) | rclpy, subprocess |
| `test_supervisor_explore.py` | EXPLORING flow with fake `explore` server (003-R14, R31) | rclpy, subprocess |
| `test_supervisor_cancel_before_log.py` | cancel leaves before any log call (005-R34) | rclpy |
| `fake_cover_server.py`, `fake_explore_server.py` | helper processes (killed mid-goal; `--silent`, `--finish`) | not tests |
| `nav_fakes.py`, `ros_warmup.py` | shared fake Nav2 and action-server warm-up | not tests |

## How to run

`scripts/test-docker.sh` (both distros) or `scripts/test-docker.sh lyrical`. One test, only if ROS is on the host
(from CLAUDE.md, not verified here): `cd src/vacuum_supervisor && /usr/bin/python3 -m pytest test/test_submode_machine.py -k R07`.

## Specs and requirements

001, 003, 005, 012 (see each file). Test names start with the requirement ID.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Second `rclpy.init()` in the same domain | flapping or undiscovered servers | keep the per-test domain fixture (range 70-99) |
| Tests that kill a child process | timing dependent; no flaky test listed by the repo | keep the 4.0 s margin |
