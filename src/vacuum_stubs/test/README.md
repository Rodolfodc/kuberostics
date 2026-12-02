# vacuum_stubs tests

## What it does

Checks the pure cores, the stub nodes' wiring and a clean SIGINT shutdown. No simulator.

## Layout

| File | What it covers | Requirement IDs | Pure or ROS |
|---|---|---|---|
| `conftest.py` | random `ROS_DOMAIN_ID` per test in 10-39, LOCALHOST discovery | Art. X | fixture |
| `test_stub_cores.py` | `CoverageRamp`, `EscapeScript` (succeed, fail, hang), `StuckStub` | 001-R06, R07, R16 | pure |
| `test_stub_nodes.py` | lifecycle nodes, action goals, mux publication, trigger service (in-process rclpy, skipped without rclpy) | 001-R06, R07, R16 | rclpy |
| `test_escape_shutdown.py` | real `main()` exits cleanly on SIGINT with a goal running | 001-R07 | subprocess |

## Running

`scripts/test-docker.sh` (both distros) or `scripts/test-docker.sh lyrical`. Single test: not verified here.

## Specs and requirements

001-R06, 001-R07, 001-R16.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| SIGINT with a running goal | previously `RCLError` (flaky under load) | keep the hardened `main()` |
