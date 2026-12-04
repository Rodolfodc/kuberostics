# vacuum_mapping

Mapping support for the vacuum robot (spec 003): room segmentation, room tracking and labelling, map file I/O, a map divergence tool and an optional frontier exploration server. Pure-Python cores with thin lifecycle nodes.

## What it does

- `room_segmenter` turns the occupancy `/map` into rooms (erosion by half a door width, seeds, nearest-seed growth), keeps room indexes stable across runs and serves user labels. Rooms are the unit coverage (spec 005) works on.
- `exploration_server` is optional and late: it serves `Explore` and sends frontier goals to Nav2 as `NavigateToPose`. It starts with `skeleton.launch.py mapping:=true` (003-R35; `explore_on_start:=true` makes the supervisor use it, default false), and alone with `exploration.launch.py`. It publishes no velocity (Nav2's controller drives on `/myRobot/mux/nav`).
- `map_diff` is a command line tool, not a node: it reports how far a regenerated map drifted from the committed one.
- `mapping.launch.py` runs SLAM (`slam_toolbox`, `config/slam_toolbox.yaml`, loop closing off) or serves a saved map (`map_server`) next to `room_segmenter`; there is no SLAM code here, only the launch, the parameters and the pure `core/mapping_plan.py`. `odom_tf_bridge` and `maps/` are not here.
- `Raster` helpers from the cores (`erode`, `Raster`, cell codes) are also imported by `vacuum_coverage`.

## Mapping

| Mode | `/map` | `map -> my_robot_odom` | Managed nodes |
|---|---|---|---|
| SLAM (`map_file` empty) | `slam_toolbox` | `slam_toolbox` | `slam_toolbox`, `map_saver`, `room_segmenter` |
| `map_file:=<yaml>` | `map_server` | static `map_tf_static`, from `<map>_rooms.yaml` | `map_server`, `room_segmenter` |

`slam_toolbox` is already a LifecycleNode on Jazzy (2.8.5) and Lyrical (2.10.0), so the Nav2 lifecycle manager drives
it directly. Times are wall time (`use_sim_time` false). Odometry arrives at about 2 Hz and scans at about 5 Hz: a
scan waits up to `transform_timeout` (at least 1 s) for the odometry TF, in a queue of 10. `sim_slowdown:=f` also
makes slam_toolbox accept scans and redraw the map `f` times less often.

### SLAM limits

Measured in the simulator (PR #103 round 4, **Jazzy only**, one 1223 s route, branch defaults). These are results, not guarantees.

| Item | Result |
|---|---|
| Map | usable; final pose error 0.02 m; median wall distance 0.100 m |
| Segmenter | 2 regions found on that map |
| Coverage of the house | 6 of 10 rooms covered |
| Strict `map -> odom` TF criteria | NOT met: 13 TF steps above 5 cm (max 0.64 m); yaw range 0.19 rad (transient) |
| `do_loop_closing: true` | diverges (final error 2.0 m, 67 TF steps, max 2.41 m), so it stays `false`; consequence: drift is not corrected on revisits |
| `correlation_search_space_dimension` 1.0 | worsened a TF excursion from 0.25 m to 0.8 m; a smaller window is untested |
| Lyrical | builds and passes the launch and unit tests, but SLAM is NOT tested in the simulator on Lyrical |

`config/slam_toolbox.yaml` carries the same notes next to the values. Nav2 plans on a `map -> odom` TF that can step by tens of centimetres, so treat SLAM mode as experimental; `map_file` mode (saved map plus static TF) is the stable path.

### Map the house by teleoperation

Local only (needs CoppeliaSim). `REPO` = the checkout that holds `.sim/myRobotLaserFixed.ttm` (see `models/README.md`;
the House scene has no robot) and `.venv`; `WS` = the checkout with this package.

Host, simulator (one live session at a time: one simulator on port 23000, ROS domain 231, the manual live-simulator
domain of spec 000 section 7). The setup script puts the robot at the living-room centre and starts the simulation:

```bash
cd $REPO
SIM_HEADLESS=0 tools/sim.sh start
.venv/bin/python tools/sim_bench/bridge_live_setup.py
```

Container (`--network host`; the domain set here reaches every `docker exec`; `/maps` survives the container):

```bash
mkdir -p $HOME/vacuum_maps
docker run -d --name slammap-jazzy --network host --cpus=4 -e ROS_DOMAIN_ID=231 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v $WS:/repo:ro -v $HOME/vacuum_maps:/maps --entrypoint sleep osrf/ros:jazzy-desktop-full infinity
docker exec slammap-jazzy bash -c 'mkdir -p /ws/src && cp -r /repo/src/vacuum_* /ws/src/ && cd /ws && apt-get update -qq &&
  { [ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init; } && rosdep update --rosdistro jazzy &&
  rosdep install --from-paths src --ignore-src -r -y && apt-get install -y -qq python3-pip &&
  pip install --break-system-packages coppeliasim-zmqremoteapi-client &&
  source /opt/ros/jazzy/setup.bash && colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3'
```

Three terminals, in this order (each stays open):

```bash
# 1: bridges (they define the origin of the map: do not restart them or the simulator while mapping)
docker exec -it slammap-jazzy bash -c 'source /ws/install/setup.bash; ros2 launch vacuum_sim_bridge sim_bridges.launch.py'
# 2: twist_mux, supervisor, safety nodes and mapping
docker exec -it slammap-jazzy bash -c 'source /ws/install/setup.bash; ros2 launch vacuum_bringup skeleton.launch.py \
    with_ia368ii:=false with_wheel_bridge:=false with_teleop:=false mapping:=true sim_slowdown:=5 maps_dir:=/maps'
# 3: teleoperation
docker exec -it slammap-jazzy bash -c 'source /ws/install/setup.bash; ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args -r cmd_vel:=/myRobot/mux/teleop -p stamped:=false -p speed:=0.2 -p turn:=0.6'
```

Drive slowly, turn slowly or stop to rotate (scan and odometry are stamped after separate simulator reads, so fast
turns can smear walls) and keep to short, slow passes: loop closing is OFF (see "SLAM limits"), so revisiting places does not correct drift. The stop lock is off at start-up and without a mode publisher the
supervisor stays idle, so teleop drives. Then stop, wait longer than `map_update_interval` (2 s x `sim_slowdown`) and
save `house.yaml`, `house.pgm` and `house_rooms.yaml` to `$HOME/vacuum_maps` (written by root):

```bash
docker exec slammap-jazzy bash -c 'source /ws/install/setup.bash; ros2 service call /myRobot/map/save std_srvs/srv/Trigger'
```

Reuse it: restart the simulator, the setup script (same start pose) and terminal 1, then in terminal 2 replace
`sim_slowdown:=5 maps_dir:=/maps` with `map_file:=/maps/house.yaml` (add `nav:=true with_sequencer:=true
sim_slowdown:=<f>` for navigation). When done: `docker rm -f slammap-jazzy` and `tools/sim.sh stop`.

Do not add `map_tf:=true`: mapping already owns `map -> my_robot_odom` and the launch refuses both.

## Layout

| Path | Role | Main classes/functions | Pure or ROS |
|---|---|---|---|
| `vacuum_mapping/` | the Python package: two nodes, map and rooms file I/O, CLI (see its README) | `RoomSegmenterNode`, `ExplorationServerNode`, `read_map`, `read_rooms` | mixed |
| `vacuum_mapping/core/` | all decisions (see its README) | `RoomSession`, `RoomSegmenter`, `ExplorationSession` | pure |
| `launch/mapping.launch.py` | SLAM or saved map plus `room_segmenter`; args `map_file`, `map_name`, `maps_dir`, `slam_params_file`, `sim_slowdown`; started by `skeleton.launch.py mapping:=true` | `generate_launch_description` | launch |
| `config/slam_toolbox.yaml` | slam_toolbox parameters (loop closing off, see SLAM limits) | | data |
| `launch/exploration.launch.py` | runs `exploration_server` alone; args `autostart` (true), `map_loaded` (false) | `generate_launch_description` | launch |
| `config/room_rules.yaml` | placeholder detection class -> room label and vote weight (refrigerator, oven, bed, toilet, ...); real classes come with spec 004; installed to `share/vacuum_mapping/config` | | data |
| `test/` | pytest, in-process rclpy and launch tests (see its README) | | both |
| `setup.py`, `setup.cfg` | ament_python install; entry points `map_diff`, `room_segmenter`, `exploration_server`; installs `config/room_rules.yaml`, `config/slam_toolbox.yaml` and the mapping and exploration launches | | build |
| `package.xml` | deps: numpy, pyyaml, `vacuum_grid`, `vacuum_interfaces`, nav2_msgs, tf2_ros_py, launch, `slam_toolbox`, `nav2_map_server`, `nav2_lifecycle_manager` | | build |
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

Per-file table in `test/README.md`. Cited IDs: 003-R05 to R07, R09 to R13, R16 to R23, R26, R27, R30 to R34, 005-R34. Run all: `scripts/test-docker.sh [jazzy|lyrical]`. One file (existing README command): `cd src/vacuum_mapping && python3 -m pytest -q test/test_room_segmenter.py -k R17` (needs numpy, pyyaml, pytest; the node and launch tests also need rclpy). No flaky tests are recorded by the repository.

## Specs and requirements

`specs/003-*` (mapping), 003-R05 to R07, R09 to R13, R16 to R23, R26, R27, R30 to R34; 005-R34 (supervisor watchdog stand-in in the kill test); spec 009a (`/detections_markers`); decisions D-18 to D-20; Q-16 (no scipy/OpenCV).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Redundant lifecycle transition on Jazzy | rclpy raises out of `change_state` | `exploration_server` overrides the callback and spins with `spin_resilient` |
| `RoomSegmenter` output | 0 for occupied, unknown and unreachable cells; the node sets -1 on unknown cells for `room_labels` | keep that conversion in the node |
| `RoomTracker` with a different grid shape | logs a WARNING, every room gets a new index | `RoomSession` avoids it via centroids; use the session, not the tracker alone |
| `map_file` mode, first odometry | the odometry restarts at zero; the start pose recorded in the rooms file is only checked by a warning | start the robot at the recorded pose |
| `exploration_server` with `mapping.launch.py` | started only with `with_exploration:=true` (the skeleton passes it): then `map_loaded` follows the mode and the timeouts follow `sim_slowdown` (003-R35) | without the flag use `exploration.launch.py` and pass `map_loaded` yourself |
| `odom_source:=laser` | not implemented: 003-R01 is PARTIAL (only `sim` odometry) | n/a |
| `write_map` | writes free 0.196 (was 0.25), so `map_server` keeps pixel 205 unknown | n/a |
| SLAM mode | `/map` and `map -> odom` come from slam_toolbox; TF can step (see SLAM limits) | prefer `map_file` for navigation runs |
| `MapDiff` | O(N * M) in occupied cells; differing resolutions compare at the finer one | keep maps small |
| `RoomLabeler` ties and repeated detections | tie keeps the current label; vote inflation across frames is not de-duplicated by the labeler (the buffer dedups by marker id) | open question for the architect |
| `explored` | `room_segmenter` does not consume it | n/a |
| Kill test | uses a stand-in for the supervisor watchdog (005-R34), PARTIAL | replace when the supervisor handles `explore` |
| Adding a segmentation method | must return int32 labels, 0 = no room, 1..N in scan order, deterministic, no I/O | follow the `SegmentationMethod` protocol in `core/room_segmenter.py` and copy its tests |
