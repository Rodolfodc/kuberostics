# vacuum_safety (Python package)

Pure `StopGuard` logic plus its thin ROS node. Interface: `../README.md`.

## What it does

Turns the stop lock into an explicit zero-velocity command on `/myRobot/mux/stop`. On the robot.

## Layout

| File | Role | Main classes/functions | Pure / glue |
|---|---|---|---|
| `__init__.py` | empty | | |
| `stop_guard_core.py` | latched lock, zero command, counters | `StopGuard` (`on_lock`, `command`, `snapshot`) | pure |
| `stop_guard_node.py` | LifecycleNode wiring, timers, telemetry, ordered shutdown | `StopGuardNode`, `main` | ROS glue |

## How it works

The core only says what to publish; the node decides when (`publish_rate_hz`) and does the publishing (toolbox
style, D-19). Transitions of the lock are logged (WARN on engage, INFO on release).

## Tests

`../test/test_stop_guard_core.py` (core), `test_stop_guard_node.py` (node), `test_stop_guard_shutdown.py` (SIGINT).

## Specs and requirements

001-R10, 001-R19, D-22.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Adding publishers in the core | breaks the pure-Python rule | keep ROS in the node |
