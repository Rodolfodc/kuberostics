# vacuum_stubs (Python package)

Pure cores of the three stubs, one thin node each, and a shared telemetry helper. Interface: `../README.md`.

## What it does

Each stub is a pure core (no ROS imports) plus a LifecycleNode that owns the clock, the publishing and the action
server. On the robot (skeleton default) and in tests.

## Layout

| File | Role | Main classes/functions | Pure / glue |
|---|---|---|---|
| `__init__.py` | empty | | |
| `coverage_core.py` | constant command and fake ratio | `CoverageRamp`, `MAX_FAKE_RATIO`, `FAKE_RATIO_PER_S` | pure |
| `escape_core.py` | timed reverse/turn script and outcome | `EscapeScript`, `ScriptStep`, `OUTCOMES` | pure |
| `stuck_core.py` | counts triggers, returns the cause | `StuckStub` | pure |
| `telemetry.py` | builds the one-status `DiagnosticArray`; shared QoS | `build_diagnostics`, `QOS_IA368II` | ROS helper |
| `coverage_server_node.py` | `CoverRoom` action server | `CoverageServerNode`, `main` | ROS glue |
| `escape_server_node.py` | `Escape` action server, signal-safe `main()` | `EscapeServerNode`, `main` | ROS glue |
| `stuck_detector_node.py` | trigger service -> `StuckEvent` | `StuckDetectorNode`, `main` | ROS glue |

## How it works

`EscapeScript.step(elapsed)` returns a `ScriptStep(command, done, success)`; the node publishes the command and
feeds back `elapsed_s`. `escape_server` handles SIGINT/SIGTERM itself and aborts a running goal while the context is
still valid (otherwise `RCLError: context is invalid` appeared under load).

## Tests

`../test/test_stub_cores.py` (cores), `test_stub_nodes.py`, `test_escape_shutdown.py`.

## Specs and requirements

001-R06, 001-R07, 001-R16.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Stuck event pose | zero position, identity quaternion, empty `scan_ranges` | stub only; real data comes from `vacuum_coverage` |
