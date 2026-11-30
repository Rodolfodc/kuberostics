# vacuum_coverage

Real coverage of spec 005. Contains the pure-Python cores only (no ROS imports, D-18/D-19):

| Class | File | Role |
|---|---|---|
| `RegionBuilder` | `core/region_builder.py` | which cells a `CoverRoom` goal cleans (005-R16) |
| `CoveragePlanner` | `core/coverage_planner.py` | boustrophedon waypoints (005-R17) |
| `CoverageTracker` | `core/coverage_tracker.py` | covered mask and `covered_ratio` (005-R21) |
| `CoverageSession`, `ResumeStore` | `core/coverage_session.py` | retry-once-then-skip, timeouts, early success, resume (005-R20, R21, R32; `target_ratio` 0.95, degraded success from `min_acceptable_ratio` 0.70) |

Grid code is reused from `vacuum_mapping` (`Raster`, `erode`); `core/grid_ops.py` adds `dilate` and the
reachable/coverable masks. A shared `vacuum_grid` package is planned by T309 of spec 003.

| `CoverageRun` | `core/coverage_run.py` | one goal from region to result: builds region, lanes, tracker and session, keeps the resume store, validates the configuration (005-R16, R21, R32) |

## `coverage_server` node (T511, T513)

`coverage_server` (`vacuum_coverage.coverage_server_node`, executable `coverage_server`) is the real node behind
`/myRobot/cover_room`. It sends each lane waypoint to Nav2 as a `NavigateToPose` goal and **publishes no
velocity** (D-24, 005-R19): Nav2's `controller_server` drives on `/myRobot/mux/nav`, and `/myRobot/mux/coverage`
stays reserved for the stub. It publishes `/myRobot/coverage/path`, `/myRobot/coverage/covered` and
`/myRobot/telemetry/coverage_server`.

- Parameters: exactly the `coverage_server` block of `contracts/topics.yaml` (the "stub only" ones are not declared).
  Robot radius, tool radius, lane spacing and `margin_m` are placeholders until the robot profile exists; the
  speeds belong to the Nav2 controller configuration, not to this node.
- Slow simulator: `coverage.launch.py sim_slowdown:=<factor>` (default `1.0`, nothing overridden) multiplies
  `waypoint_timeout_s`, `coverage_timeout_s` and `resume_window_s` (`core/slowdown.py`, defaults read from
  `CoverageConfig`). Use the same factor as on `nav.launch.py`; at 0.09x real time use about 11.
- Constants, not parameters (the contract lists none yet): TF frames `map` and `base_link`.
- Goals are rejected while there is no `/map`, no TF, no `/navigate_to_pose` server (005-R36), an unknown
  `room_id` (the room topics wait for the Room messages of spec 003, so any non-empty `room_id` is unknown for now)
  or another goal is running. `configure` and `activate` never wait for Nav2 (core starts before nav, 005-R35).
- Result: success at `covered_ratio >= 0.95`; degraded success (`success=true`, `covered_ratio` below 0.95) from
  0.70; failure below that, on too many skipped waypoints or on `coverage_timeout_s`.
- Lifecycle: a redundant or impossible transition (activate while active, configure while configured) answers
  `success=false` and the node keeps running (test `test_R27_redundant_lifecycle_transitions...`). Recorded
  result: Lyrical's rclpy already does that; Jazzy's rclpy raises out of the `change_state` service callback, which
  ended the process (seen in the launch test). The node overrides the callback to catch it, and `main` spins with
  `spin_resilient` as a backstop, so lifecycle manager retries are safe on both distros.
- Pose sampling: `covered_ratio` credits the cells under the poses read from TF by a 50 Hz timer of its own
  (`POSE_PERIOD_S`), not by the decision loop. Hops up to `max_pose_gap_m` (1 m, constant of `CoverageRun`) are
  bridged with a straight segment; a longer jump credits only its end. Robot speed times the largest gap between
  samples must stay under 1 m (0.2 m/s real robot: no issue). Telemetry reports `pose_samples`, `max_pose_hop_m`,
  `max_poll_gap_s` and `unbridged_hops` to check it. History: while the poses were read inside the decision loop, a
  launch test on Jazzy measured a loop gap of 1.9 s (3 unbridged hops, ratio 0.74); the separate sampler removed
  the dependence on that loop, but on a loaded shared host the whole process still stalled 1 to 1.6 s now and
  then (the sampler timer itself had that gap), which the launch test reports through `unbridged_hops`. A further node-side step, if ever needed, is sampling on TF callbacks.
- Run alone: `ros2 launch vacuum_coverage coverage.launch.py` (autostart configure + activate); needs `/map`,
  TF `map -> base_link` and a `NavigateToPose` server (the tests use fakes).
- Tests: `test_coverage_run.py` (pure), `test_coverage_server_node.py` (in-process rclpy with a fake Nav2) and
  `test_coverage_launch.py` (launch_testing). ROS_DOMAIN_ID is drawn from 1-5 by `test/conftest.py`,
  disjoint from every other allocation: sim bridge 6-9, stubs 10-39, safety 40-69, supervisor 70-99, bringup 100-129, sequencer
  graph 130-159, detection 160-189, contract tests 190-219, mapping 220-229 (230 and 231: tools/probes and sim bridge scripts, 232: vacuum_cloud_sync and the cloud pod; Fast DDS maximum 232); domain 0 is the
  default and is kept free.

Test: `cd src/vacuum_coverage && PYTHONPATH=../vacuum_mapping python3 -m pytest test`.

## `stuck_detector` and `escape_server` nodes (T508, T509, T513)

Real nodes behind the stubs of `vacuum_stubs`, same node names, topics, action and service (005-R26).
`launch/stuck_escape.launch.py` runs the pair alone (`autostart:=false` leaves them unconfigured for
`lifecycle_manager_core`); it sets `escape_server` `outcome: auto` (005-R33). `skeleton.launch.py real_nodes:=true`
includes it.

- `stuck_detector` (`StuckCore` + `core/sensor_cache.py`): command on `/myRobot/cmd_vel`, odometry, laser, TF
  `map -> base_link` (odometry pose plus a WARN when TF is missing), optional bumper, `~/trigger` kept. Parameters:
  the `stuck_detector` block of the contract. Publishes nothing but `StuckEvent` and telemetry.
- `escape_server` (`EscapeSession` in `core/escape_session.py` around `EscapeScript`): publishes ONLY on
  `/myRobot/mux/escape` at `publish_rate_hz`; front and rear clearance from the live `/scan`; the scan geometry is
  the live laser's (full circle from -pi if none was received). Goal timeout `goal.timeout_s` or
  `default_timeout_s`. No odometry (or older than 1 s) fails the goal without driving blind.
- Goal status: success and failure are both `SUCCEEDED` with `result.success`; cancel is `CANCELED`;
  deactivation and shutdown are `ABORTED`. Every end publishes one zero `Twist` (only if the robot was commanded)
  and then goes silent; `twist_mux` releases the input at its 0.5 s timeout.
- `outcome`: `auto` (script) or the stub behaviours `succeed`, `fail`, `hang` (reverse, turn, then the outcome;
  `hang` holds a zero command until cancel or timeout).
- Learned escape (spec 008-R14 to R18), launch arguments of `stuck_escape.launch.py` and parameters of
  `escape_server`:
  - `strategy`: `scripted` (default, behaviour of spec 005) or `policy` (the learned policy replaces the primary
    phase, then the fallback sweep; applies only with `outcome: auto`). The configure fails when the policy action
    table (0.15 m/s, 1.0 rad/s) exceeds the speed limits.
  - `policy_path`: weights file (`.json` plus its `.sha256` sidecar), default empty. Empty, missing or rejected
    weights run the scripted escape. The file is read only while the mode (`mode_topic`) is `CHARGED` and no goal is
    running, on the change to `CHARGED` and then every `policy_check_period_s`; a rejected file keeps the weights
    already loaded. `skeleton.launch.py` passes the same resolved path here and to `cloud_sync` (009b-R07).
  - Telemetry: `policy_loaded`, `policy_sha256`, `policy_run_id`, `policy_loads`, `policy_rejects`, `last_phase`,
    `policy_steps_last_goal` and more (contract note of `/myRobot/telemetry/escape_server`).
- Tests use ROS domains 1-5 (this package), one context per test, serialized by colcon with the other tests of the
  package; `test/world_fixtures.py` is a fake odometry and laser world that obeys only `mux/escape`.
