# vacuum_mapping

Mapping support for the vacuum robot (spec 003): room segmentation, room tracking and labelling, map file I/O, a map divergence tool and an optional frontier exploration server. Pure-Python cores with thin lifecycle nodes.

## What it does

- `room_segmenter` turns the occupancy `/map` into rooms (erosion by half a door width, seeds, nearest-seed growth), keeps room indexes stable across runs and serves user labels. Rooms are the unit coverage (spec 005) works on.
- `exploration_server` is optional and late: it serves `Explore` and sends frontier goals to Nav2 as `NavigateToPose`. It is not in any default launch and publishes no velocity (Nav2's controller drives on `/myRobot/mux/nav`).
- `map_diff` is a command line tool, not a node: it reports how far a regenerated map drifted from the committed one.
- SLAM itself and `mapping.launch.py` are NOT in this package on main; `odom_tf_bridge` and `maps/` are not here either.
- `Raster` helpers from the cores (`erode`, `Raster`, cell codes) are also imported by `vacuum_coverage`.

## Layout

| Path | Role | Main classes/functions | Pure or ROS |
|---|---|---|---|
| `vacuum_mapping/` | the Python package: two nodes, map and rooms file I/O, CLI (see its README) | `RoomSegmenterNode`, `ExplorationServerNode`, `read_map`, `read_rooms` | mixed |
| `vacuum_mapping/core/` | all decisions (see its README) | `RoomSession`, `RoomSegmenter`, `ExplorationSession` | pure |
| `launch/exploration.launch.py` | runs `exploration_server` alone; args `autostart` (true), `map_loaded` (false) | `generate_launch_description` | launch |
| `config/room_rules.yaml` | placeholder detection class -> room label and vote weight (refrigerator, oven, bed, toilet, ...); real classes come with spec 004; installed to `share/vacuum_mapping/config` | | data |
| `test/` | pytest, in-process rclpy and launch tests (see its README) | | both |
| `setup.py`, `setup.cfg` | ament_python install; entry points `map_diff`, `room_segmenter`, `exploration_server`; installs `config/room_rules.yaml` and the exploration launch | | build |
| `package.xml` | deps: numpy, pyyaml, `vacuum_grid`, `vacuum_interfaces`, nav2_msgs, tf2_ros_py, launch. `<description>` is outdated (mentions only the cores) | | build |
| `resource/vacuum_mapping` | empty ament index marker | | build |

## ROS interface

Both nodes are `LifecycleNode`s (under `lifecycle_manager_core` in a full bring-up). Contract: `specs/000-system/contracts/topics.yaml`.

| Node | Name | Type | Direction | Purpose |
|---|---|---|---|---|
| room_segmenter | `/map` | `nav_msgs/OccupancyGrid`, latched | in | map to segment |
| room_segmenter | `observations_topic` (`/detections_markers`) | `visualization_msgs/MarkerArray` | in | detections for rule labels |
| room_segmenter | `/myRobot/map/room_labels` | `nav_msgs/OccupancyGrid`, latched | out | label per cell (-1 unknown) |
| room_segmenter | `/myRobot/map/rooms` | `vacuum_interfaces/RoomArray`, latched | out | rooms with labels |
| room_segmenter | `/myRobot/telemetry/room_segmenter` | `DiagnosticArray` | out | counters, 1 Hz |
| room_segmenter | `/myRobot/map/segment` | `std_srvs/Trigger` | service | segment the last map |
| room_segmenter | `/myRobot/map/save` | `std_srvs/Trigger` | service | write map and rooms file, then segment |
| room_segmenter | `/myRobot/rooms/set_label` | `vacuum_interfaces/srv/SetRoomLabel` | service | user label (persisted) |
| exploration_server | `/map` | `OccupancyGrid`, latched | in | frontier source |
| exploration_server | TF `map -> base_link` | TF | in | robot position |
| exploration_server | `/myRobot/explore` | `vacuum_interfaces/action/Explore` | action server | exploration goal |
| exploration_server | `nav_action` (`/navigate_to_pose`) | `nav2_msgs/action/NavigateToPose` | action client | frontier goals |
| exploration_server | `/myRobot/map/explored` | `std_msgs/Bool`, latched | out | sole publisher |
| exploration_server | `/myRobot/notifications` | `vacuum_interfaces/msg/Notification` | out | WARN `EXPLORATION_INCOMPLETE` |
| exploration_server | `/myRobot/telemetry/exploration_server` | `DiagnosticArray` | out | counters, 1 Hz |

| Parameter (node) | Default | Meaning |
|---|---|---|
| `door_width_m` (room_segmenter) | 0.9 | erosion width that separates rooms at doors |
| `min_room_area_m2` (room_segmenter) | 2.0 | smaller rooms are dropped |
| `min_votes` (room_segmenter) | 2 | observations needed for a rule label |
| `rules_file` (room_segmenter) | `config/room_rules.yaml` | rule table; missing file disables automatic labels |
| `map_name`, `map_file` (room_segmenter) | `house`, empty | rooms file is `<dir of map_file or maps>/<map_name>_rooms.yaml`; with `map_file` it segments at start-up |
| `start_pose_xyyaw` (room_segmenter) | `[0, 0, 0]` | robot start pose stored in the rooms file |
| `min_frontier_cells`, `gain_weight`, `robot_radius_m` (exploration_server) | 8, 0.05, 0.18 | frontier filter and ordering |
| `frontier_timeout_s`, `explore_timeout_s`, `max_blacklist_ratio` (exploration_server) | 60, 900, 0.5 | goal bounds |
| `map_loaded` (exploration_server) | false | true publishes `explored` true at configure |
| `nav_action` (exploration_server) | `/navigate_to_pose` | Nav2 action name |

## How it works

- Data flow: map file -> `read_map` -> `Raster` -> `RoomSegmenter` raw labels -> `RoomTracker` stable indexes -> `RoomLabeler` rule labels; user labels (`LabelSource.USER`) are never overwritten and are saved on every change (`next_index` guarantees indexes are never reused).
- `RoomSession` is the state behind `room_segmenter`. When the previous label raster has a different shape (restart, or the map grew) it re-seeds the previous result from room centroids, so labels survive.
- `ObservationBuffer` keys markers by id, because the projector republishes its whole set every ~2 s; repeats would otherwise inflate votes.
- Exploration: `ExplorationSession.step` returns SEND, WAIT, CANCEL or DONE; a frontier is retried once, then blacklisted; it is also blacklisted after `max_reaches` (3, constructor argument) reaches that still leave a frontier. A cancel suspends the session (blacklist, counters, clock origin kept) and the re-sent goal resumes it (003-R32). Ends on `explore_timeout_s` or blacklisted/seen above `max_blacklist_ratio`.
- Fixed constants, not parameters: frames `map`/`base_link`, loop 0.05 s, feedback 0.5 s, telemetry 1 Hz.
- `map_io` supports only binary PGM (P5), 8 bit, yaw 0, the `map_saver` format; pixel 205 is always unknown.

## Tests

Per-file table in `test/README.md`. Cited IDs: 003-R09 to R13, R16 to R23, R26, R30 to R34, 005-R34. Run all: `scripts/test-docker.sh [jazzy|lyrical]`. One file (existing README command): `cd src/vacuum_mapping && python3 -m pytest -q test/test_room_segmenter.py -k R17` (needs numpy, pyyaml, pytest; the node and launch tests also need rclpy). No flaky tests are recorded by the repository.

## Specs and requirements

`specs/003-*` (mapping), 003-R09 to R13, R16 to R23, R26, R30 to R34; 005-R34 (supervisor watchdog stand-in in the kill test); spec 009a (`/detections_markers`); decisions D-18 to D-20; Q-16 (no scipy/OpenCV).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Redundant lifecycle transition on Jazzy | rclpy raises out of `change_state` | `exploration_server` overrides the callback and spins with `spin_resilient` |
| `RoomSegmenter` output | 0 for occupied, unknown and unreachable cells; the node sets -1 on unknown cells for `room_labels` | keep that conversion in the node |
| `RoomTracker` with a different grid shape | logs a WARNING, every room gets a new index | `RoomSession` avoids it via centroids; use the session, not the tracker alone |
| `MapDiff` | O(N * M) in occupied cells; differing resolutions compare at the finer one | keep maps small |
| `RoomLabeler` ties and repeated detections | tie keeps the current label; vote inflation across frames is not de-duplicated by the labeler (the buffer dedups by marker id) | open question for the architect |
| `explored` | `room_segmenter` does not consume it | n/a |
| Kill test | uses a stand-in for the supervisor watchdog (005-R34), PARTIAL | replace when the supervisor handles `explore` |
| Adding a segmentation method | must return int32 labels, 0 = no room, 1..N in scan order, deterministic, no I/O | follow the `SegmentationMethod` protocol in `core/room_segmenter.py` and copy its tests |
