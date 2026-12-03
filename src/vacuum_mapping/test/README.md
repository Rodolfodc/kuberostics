# vacuum_mapping/test

pytest, in-process rclpy and launch_testing tests of `vacuum_mapping`. Pure-core tests need only numpy, pyyaml and pytest; node and launch tests need rclpy and run in the distro containers. No Nav2 and no simulator.

## What it does

One test file per core or node. Test names carry the requirement (`test_003_R17_...`). Grids are tiny synthetic arrays. Node tests use fakes (`NavigateToPose` server, TF, latched `/map`).

## Layout

| File | Role | Main content | Pure or ROS |
|---|---|---|---|
| `conftest.py` | localhost discovery and a random `ROS_DOMAIN_ID` in 220-229 per test (a second `rclpy.init` in the same domain reuses the GUID and the graph flaps) | fixture | ROS env |
| `grid_fixtures.py` | tiny synthetic grids | helpers | pure |
| `mapping_fixtures.py` | synthetic robot for `mapping.launch.py`: what `vacuum_sim_bridge` publishes, in a rectangular room, no simulator | fakes | ROS |
| `exploration_fixtures.py` | fake `NavigateToPose` server moving a fake TF robot, changeable latched `/map`, synthetic grids (copy of the coverage fakes: `vacuum_coverage` depends on this package) | fakes | ROS |

## Tests

| File | Covers | Requirement IDs |
|---|---|---|
| `test_room_segmenter.py` | two rooms, door width, open plan, no label on occupied/unknown, determinism, timing | 003-R16, R17 |
| `test_room_tracker.py` | stable indexes, overlap matching | 003-R19, R20 |
| `test_room_labeler.py` | weighted vote, `min_votes`, user labels | 003-R21 |
| `test_marker_observations.py` | marker parsing, republish safety | 003-R21, R22 |
| `test_room_session.py` | segmentation, tracking, labels, persistence | 003-R16, R18 to R23, R26, R30 |
| `test_rooms_io.py` | rooms and rules files | 003-R21, R23, R30 |
| `test_map_io.py` | nav2 map read/write and the `map_diff` command | 003-R33, R34 |
| `test_map_diff.py` | divergence report | 003-R34 |
| `test_frontier_finder.py` | frontiers, snapping, ordering | 003-R09 |
| `test_grid_conventions.py` | `GridView` and `Raster` agree | 003-R09 |
| `test_exploration_session.py` | retry, blacklist, timeouts, resume | 003-R10, R11, R31, R32 |
| `test_room_segmenter_node.py` | node glue, services, topics | 003-R18, R22, R23, R26 |
| `test_exploration_server_node.py` | node against a fake Nav2 | 003-R10 to R13, R26, R31, R32 |
| `test_mapping_plan.py` | mode, managed nodes, slow-simulator timing, recorded start pose (pure) | 003-R05, R06, R26, R30 |
| `test_mapping_launch_actions.py` | actions `mapping.launch.py` builds per mode (built, not launched): one owner of `/map` and of `map -> odom` | 003-R05, R06 |
| `test_mapping_slam_launch.py` | launch_testing, SLAM mode with the synthetic robot of `mapping_fixtures.py` (real `slam_toolbox`, `map_saver`) | 003-R05 |
| `test_mapping_map_file_launch.py` | launch_testing, `map_file` mode (real `map_server`, static TF, `room_segmenter`) | 003-R06, R18, R27 |
| `test_exploration_launch.py` | launch_testing of `exploration.launch.py` | 003-R10, R13, R26, R31 |
| `test_exploration_kill.py` | kill mid-goal; PARTIAL, uses a stand-in for the supervisor watchdog | 003-R31, 005-R34 |

Run one (existing README command): `cd src/vacuum_mapping && python3 -m pytest -q test/test_room_segmenter.py -k R17`. All: `scripts/test-docker.sh [jazzy|lyrical]`.

## How it works

Waits poll conditions, never fixed sleeps. The kill test spawns the real node as a subprocess (launch_testing would treat its death as failure).

## Specs and requirements

Spec 003; 005-R34 for the kill test.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Kill test | proves the real node's feedback and the cancel-all path, not the supervisor's own cancel | replace the stand-in when the supervisor handles `explore` |
| Domain range | 220-229 belongs to this package | do not reuse other packages' ranges |
