# vacuum_coverage.core

Pure-Python logic of coverage, stuck detection and escape. No ROS imports (D-18, D-19): the caller owns clocks, topics and policy; every core takes `t` and a logger callback (D-20).

## What it does

The nodes in the parent folder call these classes. Coverage chain: `RegionBuilder` -> `CoveragePlanner` -> `CoverageRun` (owns `CoverageTracker`, `CoverageSession`, `ResumeStore`). Escape chain: `StuckCore` detects, `EscapeScript` computes commands, `EscapeSession` wraps one goal. `escape_policy.py` is the learned-escape toolbox (not wired to a node).

## Layout

| File | Role | Main classes/functions | Pure or ROS |
|---|---|---|---|
| `region_builder.py` | cells a goal must clean: named room, room under robot, or connected free area capped by area | `RegionBuilder`, `Region`, `UnknownRoom`, `NoRegion` | pure |
| `coverage_planner.py` | boustrophedon lane-end waypoints; pass 1 along the longer axis, each next pass rotated 90 degrees | `CoveragePlanner`, `Waypoint` | pure |
| `grid_ops.py` | `dilate`, `reachable_mask`, `coverable_mask`; erosion imported from `vacuum_mapping` | `radius_to_cells`, `dilate`, `reachable_mask`, `coverable_mask` | pure |
| `coverage_tracker.py` | covered mask and `covered_ratio` from poses or segments | `CoverageTracker` | pure |
| `coverage_session.py` | waypoint sequencing: retry once then skip, timeouts, early success, resume | `CoverageSession`, `Step`, `StepKind`, `SessionLimits`, `ResumeStore` | pure |
| `coverage_run.py` | one goal from region to result; config validation | `CoverageRun`, `CoverageConfig`, `ConfigError` | pure |
| `stuck_core.py` | sliding-window no-progress detection and bumper cause | `StuckCore`, `NO_PROGRESS`, `BUMPER` | pure |
| `escape_script.py` | deterministic escape state machine | `EscapeScript`, `EscapeConfig`, `Command`, `Result` | pure |
| `escape_session.py` | one `Escape` goal: timeout, no-odometry failure, `outcome` stubs | `EscapeSession`, `OutcomeStub`, `Final` | pure |
| `scan_utils.py` | `LaserScan` array helpers (0 rad ahead, positive left; NaN or non-positive invalid, `inf` is free) | `wrap_angle`, `side_means`, `sector_min` | pure |
| `sensor_cache.py` | stores last scan, yaw conversion, rising edge | `ScanCache`, `RisingEdge`, `quaternion_to_yaw`, `yaw_to_quaternion`, `scan_geometry_or_default` | pure |
| `slowdown.py` | scales wall-clock timeouts for a slow simulator (`sim_slowdown`) | `scaled_timeout_params`, `scaled_escape_params`, `scaled_stuck_params`, `parse_factor` | pure |
| `escape_policy.py` | learned escape (spec 008): observation builder, 8-action table, weights inference, load gate | `ObservationBuilder`, `PolicyInference`, `LoadGate`, `PolicyError` | pure (numpy) |

## How it works

`EscapeScript` states:

| From | Event | To |
|---|---|---|
| REVERSE | `reverse_m` travelled, or rear range below `rear_clearance_m` | TURN |
| TURN | angle reached, front clear | DONE (success) |
| TURN | angle reached, front blocked, attempts left | REVERSE (turn grows by `turn_deg_step`) |
| TURN | front blocked and `max_attempts` used | FALLBACK_SWEEP |
| REVERSE or TURN | `primary_budget_s` since start | FALLBACK_SWEEP |
| FALLBACK_SWEEP | 360 degrees done | FALLBACK_FACE |
| FALLBACK_FACE | turned to the heading of largest clearance, front clear | FALLBACK_ADVANCE |
| FALLBACK_FACE | same, front not clear | DONE (failure) |
| FALLBACK_ADVANCE | `fallback_forward_m` reached | DONE (success) |
| FALLBACK_ADVANCE | front below `front_stop_m` | DONE (failure) |
| any fallback state | `fallback_budget_s` expired | DONE (failure) |

The TURN target is `turn_deg_base + attempt * turn_deg_step`. The turn side is chosen once at `start` from the stuck event scan (tie: left). `coverage_session` outcomes: `target_ratio`, `exhausted`, `exhausted_degraded`, `below_min_ratio`, `coverage_timeout`, or a skip-limit reason. `escape_policy` constants (observation v1: 43 inputs, 8 actions, range cap 2.0 m) are defined once at the top of the file; `LoadGate.decide` allows a load only in mode CHARGED with no goal running and a changed hash.

## Tests

`../../test/` has one file per core, see its README.

## Specs and requirements

005-R01 to R05 (stuck), R08 to R12 (escape), R16 to R21, R32 (coverage), 008-R08, R09, R13, R16, R17 (policy).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Front range `None` | means no valid reading, NOT a clear front | pass real `sector_min` output |
| `rear_range=None` | rear check skipped | pass it only if the scan covers the rear |
| Coverage ratio with empty coverable set | returns 1.0 | check region first |
| `EscapeConfig` max speeds | placeholders | measured values pending |
| `core/` needs `vacuum_mapping` | `Raster`, `erode`, cell codes imported from it | keep `package.xml` dependency |
