# vacuum_stubs

Stub nodes `coverage_server`, `escape_server` and `stuck_detector`, so the skeleton chain runs without the real modules.

## What it does

Default of `skeleton.launch.py` (the real nodes of `vacuum_coverage`, same names, are opt-in through `real_coverage`
and `real_nodes`; launch only one set). Chain: `supervisor` -> `CoverRoom` / `Escape` actions on these stubs -> own
`/myRobot/mux/*` input -> `twist_mux`. `stuck_detector` emits a `StuckEvent` only when its trigger service is called.
Runs on the robot (skeleton) and in tests; replaced only when the real node passes the same contract tests (Art. IV).

## Layout

| Path | Role | Main classes/functions | Pure / glue |
|---|---|---|---|
| `package.xml`, `setup.py`, `setup.cfg`, `resource/vacuum_stubs` | ament_python package; console scripts `coverage_server`, `escape_server`, `stuck_detector` | | build files |
| `vacuum_stubs/` | Python package, see its README | | |
| `test/` | pytest tests, see its README | | |

No `config/` or `launch/`: started by `vacuum_bringup`.

## ROS interface

All nodes are LifecycleNodes under `lifecycle_manager_core`.

| Node | Name | Type | Direction | Purpose |
|---|---|---|---|---|
| `coverage_server` | `/myRobot/cover_room` | `CoverRoom` | action server | runs until cancelled |
| | `/myRobot/mux/coverage` | `Twist` | publish | constant command while a goal is active |
| | `/myRobot/telemetry/coverage_server` | `DiagnosticArray` | publish | goals, running, ratio |
| `escape_server` | `/myRobot/escape` | `Escape` | action server | scripted escape |
| | `/myRobot/mux/escape` | `Twist` | publish | reverse, then turn |
| | `/myRobot/telemetry/escape_server` | `DiagnosticArray` | publish | goals, outcome, last result |
| `stuck_detector` | `/myRobot/stuck_detector/trigger` | `std_srvs/Trigger` | service server | publishes one event |
| | `/myRobot/stuck` | `StuckEvent` | publish | cause `NO_PROGRESS` |
| | `/myRobot/telemetry/stuck_detector` | `DiagnosticArray` | publish | event count |

| Node | Parameter | Default | Meaning |
|---|---|---|---|
| `coverage_server` | `linear_x`, `angular_z` | 0.15, 0.0 | constant command |
| `coverage_server`, `escape_server` | `publish_rate_hz` | 10.0 | command rate |
| all | `telemetry_rate_hz` | 1.0 | diagnostics rate |
| `escape_server` | `outcome` | `succeed` | `succeed`, `fail` or `hang` |
| `escape_server` | `reverse_s`, `turn_s` | 1.0, 1.0 | phase durations |
| `escape_server` | `reverse_linear_x`, `turn_angular_z` | -0.1, 0.8 | phase commands |

## How it works

- One goal at a time (a second is rejected); goals are rejected when the node is not active; deactivating aborts a
  running goal (generation counter).
- Coverage stub: fake `covered_ratio` rises 0.01 per second, capped at 0.99, never finishes by itself.
- Escape stub: reverse for `reverse_s`, turn for `turn_s`, then finish per `outcome`. `hang` keeps publishing zero
  commands until cancelled, so the supervisor's `escape_timeout_s` path can be exercised (001-R16). `goal.timeout_s`
  is ignored on purpose. The result `strategy` is `"scripted"`.
- Stubs publish only to their own mux input (Art. III).

## Tests

See `test/README.md`; run with `scripts/test-docker.sh`.

## Specs and requirements

001-R06, 001-R07, 001-R16.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Real and stub nodes launched together | same node names collide | launch one set (`real_coverage`/`real_nodes`) |
| `outcome` not in succeed/fail/hang | `escape_server` configure fails | fix the parameter |
| Twist type | unstamped `Twist` on both distros | do not switch to stamped |
