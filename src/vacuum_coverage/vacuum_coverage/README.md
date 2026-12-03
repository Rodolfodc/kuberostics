# vacuum_coverage (Python package)

The importable package of `src/vacuum_coverage`: three lifecycle nodes plus a shared ROS helper. All decisions live in `core/`.

## What it does

Each node module is thin glue: it reads topics, TF and actions, passes values (and the time `t`) into a pure core, and performs what the core returns. See the package-root README for the chain and the ROS interface.

## Layout

| File | Role | Main classes/functions | Pure or ROS |
|---|---|---|---|
| `coverage_server_node.py` | `CoverRoom` action server; sends `NavigateToPose` goals, publishes path, covered grid and telemetry; samples TF poses on a 50 Hz timer | `CoverageServerNode`, `grid_to_raster`, `covered_to_grid`, `spin_resilient`, `main` | ROS glue |
| `stuck_detector_node.py` | feeds `StuckCore`, publishes `StuckEvent` on `/myRobot/stuck`, `~/trigger` test service | `StuckDetectorNode`, `spin_resilient`, `main` | ROS glue |
| `escape_server_node.py` | `Escape` action server; publishes only on `/myRobot/mux/escape`; brakes with one zero `Twist` at every end | `EscapeServerNode`, `main` | ROS glue |
| `node_support.py` | QoS profiles of the contract, telemetry `DiagnosticArray` builder, redundant-transition guard | `QOS_IA368II`, `QOS_DEFAULT`, `QOS_SCAN`, `build_diagnostics`, `guarded_change_state` | ROS glue (no decisions) |
| `core/` | pure logic, see `core/README.md` | | pure |
| `__init__.py` | empty | | |

## How it works

- Nodes are not decision makers: grep for `if` on cause/outcome in `core/`, not here.
- Goal rejection in `coverage_server` happens in `_on_goal` (no map, no TF, no Nav2 server, unknown room, busy), configure and activate never wait for Nav2.
- `guarded_change_state` makes a redundant lifecycle transition answer `success=false` instead of killing the process on Jazzy.

## Tests

Covered from `../test/` (see its README); node behaviour in `test_coverage_server_node.py`, `test_stuck_escape_nodes.py`, `test_escape_shutdown.py`.

## Specs and requirements

005-R16 to R22, R26, R27, R34, R36 (coverage), 005-R12 to R14 (escape), 005-R01 to R06 (stuck).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Node wiring change | contract and stub parity (005-R26) break | change `topics.yaml` in the same commit |
| New publisher in a node | violates motion rules | actuator nodes publish only to their own `/myRobot/mux/*` input |
