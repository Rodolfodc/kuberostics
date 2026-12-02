# vacuum_coverage/test

pytest and launch_testing tests of `vacuum_coverage`, plus fakes and synthetic data. Pure-core tests need no ROS; node and launch tests need rclpy and run in the distro containers.

## What it does

Each test cites its requirement in the name (`test_005_R17_...`) or docstring (Art. VIII). Node tests drive the real nodes in-process against fakes (a `NavigateToPose` server, a fake odometry and laser world); launch tests start the real processes. No Nav2 and no simulator are used.

## Layout

| File | Role | Main content | Pure or ROS |
|---|---|---|---|
| `conftest.py` | sets `ROS_DOMAIN_ID` (random 1-5) and localhost discovery before rclpy init | module-level env setup | ROS env |
| `coverage_fixtures.py` | synthetic rasters and a conservative path simulator | `rect_room` and helpers | pure |
| `world_fixtures.py` | fake odometry and laser world that obeys only `/myRobot/mux/escape` | fake robot (`door_yaw` option) | ROS |
| `node_fixtures.py` | fake `NavigateToPose` server that moves a fake TF robot, latched `/map` publisher | fakes | ROS |
| `lifecycle_client.py` | lifecycle requests to a subprocess node with retry (`wait_ready`) | helper | ROS |
| `data/` | synthetic escape policy and golden logits (see `data/README.md`) | | data |

## Tests

| File | Covers | Requirement IDs |
|---|---|---|
| `test_coverage_planner.py` | lane waypoints on synthetic grids | 005-R17 (R18 in docstring) |
| `test_region_builder.py` | region sources and unknown room | 005-R16 |
| `test_coverage_tracker.py` | covered mask, ratio, coverable mask | 005-R21 |
| `test_coverage_session.py` | retry/skip, timeouts, early success, `ResumeStore` | 005-R19 to R21, R32 |
| `test_coverage_run.py` | one goal from region to result | 005-R16, R17, R20, R21, R32 |
| `test_slowdown.py` | coverage timeout scaling and launch arg | 005-R20 |
| `test_slowdown_escape_stuck.py` | escape and stuck scaling | 005-R02, R11, R12 |
| `test_stuck_core.py` | sliding-window detection on a simulated clock | 005-R01 to R03, R05 (names carry R numbers) |
| `test_escape_script.py` | scripted escape state machine | 005-R08 to R11 |
| `test_escape_session.py` | goal timeout, no-odometry failure, outcome stubs | 005-R12 |
| `test_scan_utils.py` | sector minimum, side means, angle convention | 005-R08 |
| `test_sensor_cache.py` | scan cache, rising edge, yaw helpers | 005-R04, R05, R08 |
| `test_escape_policy.py` | observation, actions, inference, load gate | 008-R08, R09, R13, R15, R16, R17 |
| `test_coverage_server_node.py` | node wiring against fake Nav2 | 005-R16, R19 to R22, R26, R27, R31, R32, R34, R36 |
| `test_stuck_escape_nodes.py` | real stuck/escape nodes in-process | 005-R01, R02, R04 to R06, R08, R10 to R14, R26, R27 |
| `test_escape_shutdown.py` | clean SIGINT exit with a goal running | 005-R12 |
| `test_coverage_launch.py` | launch_testing of `coverage.launch.py` | 005-R16, R19, R21, R26 to R28 |
| `test_coverage_launch_radius.py` | `robot_radius_m` hand-off | 011-R06 |
| `test_stuck_escape_launch.py` | launch_testing of `stuck_escape.launch.py` | 005-R01, R04, R08, R12, R13, R26, R28, R33 |

Run one (not verified here): `cd src/vacuum_coverage && PYTHONPATH=../vacuum_mapping python3 -m pytest test/test_coverage_planner.py`. Everything: `scripts/test-docker.sh [jazzy|lyrical]`.

## How it works

Waits poll conditions, never fixed sleeps. Silence is asserted as an unchanged message count over a settle window. Timeouts run on simulated clocks in pure tests.

## Specs and requirements

Spec 005, 008, 011.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| First lifecycle request to a subprocess on Lyrical under load | may go unanswered | use `lifecycle_client.wait_ready` and retries |
| Launch test on a loaded host | the coverage process can stall 1 to 1.6 s; `unbridged_hops` reports it | the README of the package describes the pose sampler |
| `vacuum_mapping` test fixtures are not installed | local copy in `coverage_fixtures.py` | keep the two aligned |
| Domain ID | package range 1-5 | do not use other ranges in new tests |
