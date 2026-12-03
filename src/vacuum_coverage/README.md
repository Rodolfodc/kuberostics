# vacuum_coverage

Coverage, stuck detection and escape of the vacuum robot (spec 005), plus the learned-escape toolbox of spec 008. Pure-Python cores under `vacuum_coverage/core/` with three thin lifecycle nodes around them.

## What it does

- `coverage_server` serves the `CoverRoom` action: it plans boustrophedon lanes over a room and sends each lane end to Nav2 (`NavigateToPose`). It publishes no velocity; Nav2 drives on `/myRobot/mux/nav` (D-24).
- `stuck_detector` watches the command on `/myRobot/cmd_vel` against the measured motion and publishes a `StuckEvent` on `/myRobot/stuck`; the `supervisor` reacts by sending an `Escape` goal.
- `escape_server` serves the `Escape` action: a scripted reverse/turn/forward sequence published only on `/myRobot/mux/escape`, through `twist_mux` to `/myRobot/cmd_vel`.
- These are the real nodes behind the same-name stubs of `vacuum_stubs` (005-R26): same node names, topics, actions and services.
- Learned escape (spec 008-R14 to R18): `escape_server` can run the learned policy (`core/escape_policy.py`, `policy_loader.py`, `policy_session.py`, `policy_stats.py`) instead of the scripted primary phase; the scripted sweep stays as fallback. Default is `strategy: scripted`.

## Layout

| Path | Role | Main classes/functions | Pure or ROS |
|---|---|---|---|
| `vacuum_coverage/` | the Python package: three node modules plus `node_support.py` and `core/` (see its README) | `main` of each node | mixed |
| `vacuum_coverage/core/` | all decisions: region, lanes, coverage tracking, stuck, escape, slowdown, policy | `CoverageRun`, `StuckCore`, `EscapeSession` | pure |
| `launch/` | `coverage.launch.py`, `stuck_escape.launch.py` (run a module alone) | `generate_launch_description` | launch |
| `test/` | pytest and launch_testing tests, fakes, synthetic policy data | see `test/README.md` | both |
| `setup.py`, `setup.cfg` | ament_python install; entry points `coverage_server`, `stuck_detector`, `escape_server`; installs only the two launch files | | build |
| `package.xml` | dependencies (`vacuum_mapping` for `Raster`/`erode`, `vacuum_interfaces`, `nav2_msgs`, `tf2_ros_py`, numpy); test deps include `launch_testing` and `vacuum_contract_tests`. Its `<description>` still says the nodes "follow later": outdated, the nodes exist | | build |
| `resource/vacuum_coverage` | empty ament index marker | | build |

There is no `config/` folder: the parameter defaults live in code (`CoverageConfig`, `EscapeConfig`, the node constructors) and in the `parameters` blocks of `topics.yaml`.

## ROS interface

All three are `rclpy.lifecycle.LifecycleNode`s under `lifecycle_manager_core`. Names and QoS: `specs/000-system/contracts/topics.yaml`.

| Node | Name | Type | Direction | Purpose |
|---|---|---|---|---|
| `coverage_server` | `/map` (`map_topic`) | `nav_msgs/OccupancyGrid`, latched | in | map to cover |
| `coverage_server` | TF `map -> base_link` | TF | in | robot pose, sampled at 50 Hz |
| `coverage_server` | `/myRobot/cover_room` | `vacuum_interfaces/action/CoverRoom` | server | the coverage goal |
| `coverage_server` | `/navigate_to_pose` (`nav_action`) | `nav2_msgs/action/NavigateToPose` | client | one goal per lane end |
| `coverage_server` | `/myRobot/coverage/path` | `nav_msgs/Path` | out | planned lanes |
| `coverage_server` | `/myRobot/coverage/covered` | `nav_msgs/OccupancyGrid`, latched | out | covered mask |
| `coverage_server` | `/myRobot/telemetry/coverage_server` | `diagnostic_msgs/DiagnosticArray` | out | counters, ratio, pose stats |
| `stuck_detector` | `/myRobot/cmd_vel` | `geometry_msgs/Twist` | in | commanded motion |
| `stuck_detector` | `/myrobot/odom` (`odom_topic`), `/scan` (`scan_topic`) | `Odometry`, `LaserScan` | in | measured motion, scan for the event |
| `stuck_detector` | `bumper_topic` (empty = off) | `std_msgs/Bool` | in | optional bumper |
| `stuck_detector` | `/myRobot/stuck` | `vacuum_interfaces/msg/StuckEvent` | out | stuck event |
| `stuck_detector` | `/myRobot/stuck_detector/trigger` | `std_srvs/Trigger` | server | test hook (005-R06) |
| `stuck_detector` | `/myRobot/telemetry/stuck_detector` | `DiagnosticArray` | out | counters |
| `escape_server` | `/myRobot/escape` | `vacuum_interfaces/action/Escape` | server | the escape goal |
| `escape_server` | `/myrobot/odom`, `/scan` | `Odometry`, `LaserScan` | in | pose and clearances |
| `escape_server` | `/myRobot/mux/escape` | `geometry_msgs/Twist` (unstamped) | out | the only motion output |
| `escape_server` | `/myRobot/telemetry/escape_server` | `DiagnosticArray` | out | counters |

| Parameter (node) | Default | Meaning |
|---|---|---|
| `lane_spacing_m`, `robot_radius_m`, `margin_m`, `min_segment_m`, `tool_radius_m` (coverage_server) | 0.25, 0.18, 0.05, 0.30, 0.15 | lane geometry and tool size (placeholders until the robot profile) |
| `target_ratio`, `min_acceptable_ratio`, `max_skip_ratio` (coverage_server) | 0.95, 0.70, 0.3 | success, degraded success, skip limit |
| `coverage_timeout_s`, `waypoint_timeout_s`, `resume_window_s`, `max_region_area_m2` (coverage_server) | 1800, 120, 120, 150 | timeouts and region cap |
| `map_topic`, `nav_action`, `map_frame`, `base_frame`, `telemetry_rate_hz` (coverage_server) | `/map`, `/navigate_to_pose`, `map`, `base_link`, 1.0 | wiring |
| `cmd_linear_min_m_s`, `cmd_angular_min_rad_s` (stuck_detector) | 0.05, 0.20 | commands below these do not count as "commanded" |
| `window_s`, `min_translation_m`, `min_rotation_rad`, `cooldown_s` (stuck_detector) | 3.0, 0.03, 0.10, 5.0 | detection window and thresholds |
| `cmd_timeout_s`, `max_sample_gap_s`, `scan_max_age_s` (stuck_detector) | 0.5, 0.5, 0.5 | freshness limits |
| `outcome` (escape_server) | `auto` | `auto` runs the script; `succeed`/`fail`/`hang` are stub behaviours |
| `publish_rate_hz` (escape_server) | 10.0 | `mux/escape` rate |
| `strategy` (escape_server) | `scripted` | `scripted` or `policy` (learned primary phase, then fallback sweep; only with `outcome: auto`); configure fails if the policy action table (0.15 m/s, 1.0 rad/s) exceeds the speed limits |
| `policy_path`, `policy_check_period_s`, `mode_topic` (escape_server) | empty, see contract, mode topic | weights `.json` plus `.sha256` sidecar; empty, missing or rejected weights run the scripted escape; read only in mode `CHARGED` with no goal running, a rejected file keeps the loaded weights; `skeleton.launch.py` passes the same path to `cloud_sync` (009b-R07) |
| the 18 `EscapeConfig` fields (escape_server) | see `core/escape_script.py` | budgets, distances, speeds |
| `front_sector_half_width_rad`, `rear_sector_half_width_rad` (escape_server) | 0.35 | sectors for clearance |
| `reverse_s`, `turn_s`, `reverse_linear_x`, `turn_angular_z` (escape_server) | 1.0, 1.0, -0.1, 0.8 | stub-mode knobs |

## How it works

- `CoverageRun` is the glue per goal: `RegionBuilder` picks the cells (named room, room under the robot, or the free area connected to the robot capped by `max_region_area_m2`), `CoveragePlanner` makes lane end waypoints, `CoverageTracker` marks cells within `tool_radius_m` of each pose, `CoverageSession` sequences waypoints.
- `CoverageSession.step(t)` returns a `Step` (`SEND`, `WAIT`, `CANCEL`, `DONE`); the node performs it and reports `goal_result`. A failed waypoint is retried once, then skipped; too many skips (`max_skip_ratio`) fail the goal. Success at `target_ratio`, degraded success from `min_acceptable_ratio`.
- A cancelled goal is suspended in `ResumeStore`; the same room within `resume_window_s` resumes at the saved waypoint (005-R32). Active time excludes the suspension.
- `lane_spacing_m` must not exceed `2 * tool_radius_m` or `CoverageConfig.validate` raises `ConfigError` and configure fails.
- `coverable_mask` (the ratio denominator) and the planner's `reachable_mask` share one definition so the 95 % target is reachable.
- `StuckCore` integrates measured translation and wrapped yaw over a sliding window; commanded motion with less than `min_translation_m` and `min_rotation_rad` over `window_s` is `NO_PROGRESS`, then a `cooldown_s`. A bumper rising edge gives cause `BUMPER`.
- `EscapeScript`: `REVERSE -> TURN` up to `max_attempts` or `primary_budget_s`, then `FALLBACK_SWEEP -> FALLBACK_FACE -> FALLBACK_ADVANCE`, bounded by `fallback_budget_s`. `EscapeSession` adds the goal timeout and refuses to drive without odometry.
- Every core takes the time `t` from the caller (simulated clocks in tests) and a logger callback.

## Tests

Per-file table in `test/README.md`. Cited IDs: 005-R01 to R06, R08 to R14, R16 to R22, R26 to R28, R31 to R34, R36; 008-R08, R09, R13, R15, R16, R17; 011-R06.

| Group | Covers | How to run |
|---|---|---|
| pure cores (`test_stuck_core`, `test_escape_*`, `test_coverage_*`, `test_region_builder`, `test_slowdown*`, ...) | logic on simulated clocks, no ROS | `cd src/vacuum_coverage && PYTHONPATH=../vacuum_mapping python3 -m pytest test/test_stuck_core.py -k R01` (not verified here) |
| node tests (`test_*_nodes`, `test_coverage_server_node`, `test_escape_shutdown`) | in-process rclpy with fakes | `scripts/test-docker.sh [jazzy\|lyrical]` |
| launch tests (`test_*_launch*`) | real processes via launch_testing | same |

The repository records no flaky tests for this package; `test/lifecycle_client.py` documents a Lyrical issue with unanswered first lifecycle requests under load (worked around by retries).

## Specs and requirements

`specs/005-*` (coverage, stuck, escape), spec 008 (`escape_policy.py`), 003 (rasters from `vacuum_mapping`), 011 (`robot_radius_m` from the robot profile), 001 (stub parity); decisions D-18 to D-20, D-24, D-13.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Redundant lifecycle transition on Jazzy | rclpy raises out of `change_state` and would end the process | keep the `guarded_change_state` override and `spin_resilient` |
| `sim_slowdown` | scales wall-clock budgets only; odometry age 1 s and scan age limits are constants | below about 0.1x real time they need parameters (Art. I) |
| `EscapeConfig` max speeds | placeholders (0.30 m/s, 1.0 rad/s) | replace with measured wheel-bridge values |
| Motion output | unstamped `Twist` only on `/myRobot/mux/escape`; a zero `Twist` ends each escape, then silence | never publish elsewhere; the mux times out at 0.5 s |
| Grid helpers | come from `vacuum_mapping`, no `vacuum_grid` dependency in `package.xml` | keep that in mind before importing `vacuum_grid` |
| `package.xml` description | still says the nodes "follow later" | outdated; code is the source of truth |

## Details worth keeping

Launch arguments of `vacuum_bringup/launch/skeleton.launch.py` that start the real nodes (both default `false`, so the stubs of `vacuum_stubs` run unless asked):

| Argument | Starts | Notes |
|---|---|---|
| `real_coverage:=true` | the real `coverage_server` instead of the stub | needs `/map`, TF `map -> base_link` and `nav:=true` (Nav2) |
| `real_nodes:=true` | the real `escape_server` and `stuck_detector` instead of the stubs | implies `real_coverage`; node names and `lifecycle_core.yaml` are the same for both variants |
| `sim_slowdown:=<f>` | no node | forwarded to nav, coverage, stuck/escape and the supervisor `escape_timeout_s` (default 1.0) |

- **Run alone:** `ros2 launch vacuum_coverage coverage.launch.py` (autostart configure + activate; needs `/map`, TF and a `NavigateToPose` server) and `stuck_escape.launch.py` (`autostart:=false` leaves both unconfigured for `lifecycle_manager_core`; sets `escape_server` `outcome: auto`, 005-R33). Test: `cd src/vacuum_coverage && PYTHONPATH=../vacuum_mapping python3 -m pytest test`.
- **Slow simulator:** `sim_slowdown` multiplies `waypoint_timeout_s`, `coverage_timeout_s` and `resume_window_s` (`core/slowdown.py`); use the factor of `nav.launch.py` (about 11 at 0.09x real time).
- **Constants, not parameters:** TF frames `map` and `base_link` for the coverage pose.
- **Goal rejection (005-R36):** no `/map`, no TF, no `/navigate_to_pose` server, an unknown `room_id` (any non-empty id is unknown until the Room messages of spec 003 exist) or another goal running. `configure` and `activate` never wait for Nav2 (005-R35).
- **Result:** success at `covered_ratio >= 0.95`; degraded success (`success=true`, ratio below 0.95) from 0.70; failure below that, on too many skipped waypoints or on `coverage_timeout_s`.
- **Pose sampling:** a 50 Hz timer (`POSE_PERIOD_S`) credits the cells under TF poses; hops up to `max_pose_gap_m` (1 m, constant of `CoverageRun`) are bridged by a straight segment, longer jumps credit only their end. Telemetry reports `pose_samples`, `max_pose_hop_m`, `max_poll_gap_s`, `unbridged_hops`.
- **`stuck_detector`:** reads TF `map -> base_link` (WARN when missing) and an optional bumper; publishes only `StuckEvent` and telemetry.
- **`escape_server`:** scan geometry is the live laser's (full circle from -pi if none yet); goal timeout `goal.timeout_s` or `default_timeout_s`; no odometry (or older than 1 s) fails the goal. Success and failure are both `SUCCEEDED` with `result.success`; cancel is `CANCELED`; deactivation and shutdown are `ABORTED`. Every end publishes one zero `Twist` (only if the robot was commanded), then silence. `outcome` `succeed`, `fail`, `hang` (holds a zero command until cancel or timeout) are the stub behaviours.
- **Test domains:** ROS_DOMAIN_ID 1-5 drawn by `test/conftest.py`, one context per test; `test/world_fixtures.py` is a fake odometry and laser world that obeys only `mux/escape`.
