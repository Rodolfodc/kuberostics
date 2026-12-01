# vacuum_mapping

Spec 003 (mapping): `mapping.launch.py`, the `room_segmenter` and `exploration_server` nodes and their
pure-Python cores (D-18 to D-20). SLAM and map files are the native ROS 2 packages (`slam_toolbox`,
`nav2_map_server`, `nav2_lifecycle_manager`); there is no SLAM or map-server code here.

Dependencies: `numpy`, `pyyaml` (both `exec_depend` in `package.xml`). No scipy or OpenCV (Q-16 is
unresolved); the segmenter uses only numpy and plain breadth-first searches.

## Mapping

| Mode | `/map` | `map -> my_robot_odom` | Managed nodes |
|---|---|---|---|
| SLAM (`map_file` empty) | `slam_toolbox` | `slam_toolbox` | `slam_toolbox`, `map_saver`, `room_segmenter` |
| `map_file:=<yaml>` | `map_server` | static `map_tf_static`, from `<map>_rooms.yaml` | `map_server`, `room_segmenter` |

`slam_toolbox` is already a LifecycleNode on Jazzy (2.8.5) and Lyrical (2.10.0), so the Nav2 lifecycle manager drives
it directly. Times are wall time (`use_sim_time` false). Odometry arrives at about 2 Hz and scans at about 5 Hz: a
scan waits up to `transform_timeout` (at least 1 s) for the odometry TF, in a queue of 10. `sim_slowdown:=f` also
makes slam_toolbox accept scans and redraw the map `f` times less often.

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
turns can smear walls) and close the loops. The stop lock is off at start-up and without a mode publisher the
supervisor stays idle, so teleop drives. Then stop, wait longer than `map_update_interval` (2 s x `sim_slowdown`) and
save `house.yaml`, `house.pgm` and `house_rooms.yaml` to `$HOME/vacuum_maps` (written by root):

```bash
docker exec slammap-jazzy bash -c 'source /ws/install/setup.bash; ros2 service call /myRobot/map/save std_srvs/srv/Trigger'
```

Reuse it: restart the simulator, the setup script (same start pose) and terminal 1, then in terminal 2 replace
`sim_slowdown:=5 maps_dir:=/maps` with `map_file:=/maps/house.yaml` (add `nav:=true with_sequencer:=true
sim_slowdown:=<f>` for navigation). When done: `docker rm -f slammap-jazzy` and `tools/sim.sh stop`.

Do not add `map_tf:=true`: mapping already owns `map -> my_robot_odom` and the launch refuses both.

## Modules

| Module | Role | Task / requirement |
|---|---|---|
| `core/types.py` | `Raster` (cells + resolution + origin), cell codes, `Room`, `LabelSource`, logger type | shared |
| `core/map_diff.py` | `MapDiff.compare(committed, new)` -> `MapDiffReport`; `format_report()` -> Markdown | T325, 003-R34 |
| `core/room_segmenter.py` | `RoomSegmenter.segment(raster)` -> raw label raster (erosion, seeds, nearest-seed growth) | T306/T313, 003-R16, R17 |
| `core/room_tracker.py` | `RoomTracker.track(previous, raw_labels, ...)` -> `TrackedMap` with stable indexes | T306/T313, 003-R19, R20 |
| `core/room_labeler.py` | `RoomLabeler.label_rooms(...)` weighted vote of observations -> rooms | T307/T314, 003-R21 |
| `core/frontier_finder.py` | `FrontierFinder.find(grid, robot_xy, blacklist)` -> ordered `Frontier(centroid, size)`; uses `vacuum_grid.GridView` | T305/T309, 003-R09 |
| `core/marker_observations.py` | `ObservationBuffer`: `/detections_markers` markers -> `Observation`s keyed by marker id (republish-safe) | T314, 003-R22 |
| `config/room_rules.yaml` | placeholder class -> room label table (real classes come with spec 004) | T314, 003-R21 |
| `map_io.py` | nav2 `map.yaml` + `.pgm` <-> `Raster` | 003-R33, R34 |
| `rooms_io.py` | `<map>_rooms.yaml` and `room_rules.yaml` <-> dataclasses | 003-R21, R23, R30 |
| `map_diff_cli.py` | `ros2 run vacuum_mapping map_diff <committed.yaml> <new.yaml> [-o report.md]` | 003-R34 |

Rules followed: the `core/` modules never read files, topics or clocks, hold no global state, and log
through an injected `log(str)` callable (default: drop). Every result is an explicit frozen dataclass.

## Data flow

```
map.yaml/.pgm --map_io.read_map--> Raster --RoomSegmenter--> raw labels (0 = no room, 1..N scan order)
                                                                 |
   previous TrackedMap (or None) ------------------------------> RoomTracker --> TrackedMap(labels = Room.index,
                                                                                        rooms, next_index)
   observations (class, x, y) + rules --------------------------> RoomLabeler --> rooms with rule labels
   TrackedMap.rooms/next_index <--> rooms_io.read_rooms / write_rooms   (user labels survive a restart)

committed Raster + new Raster --MapDiff--> MapDiffReport --format_report--> report text
```

Notes for the future `room_segmenter` node:

- `RoomSegmenter` returns 0 for occupied, unknown and unreachable cells. The published `room_labels`
  grid needs -1 on unknown cells (003-R18): the node applies that with `raster.cells == UNKNOWN`.
- After a restart the previous label raster is not stored. Segmentation is deterministic, so segment the
  loaded map again, build a `TrackedMap` from it with the rooms read from `_rooms.yaml` (matching by
  index), and pass that as `previous`.
- `RoomLabeler` never changes rooms with `label_source == USER`, so the node can call it on every batch
  of detections.

## Run the tests

In Docker, both distros (Art. X), from the repository root:

```bash
scripts/test-docker.sh            # jazzy and lyrical
scripts/test-docker.sh lyrical
```

A single file on any machine with numpy, pyyaml and pytest:

```bash
cd src/vacuum_mapping && python3 -m pytest -q test/test_room_segmenter.py -k R17
```

Test names carry the requirement id (`test_003_R17_...`). Test grids are tiny synthetic arrays built in
`test/grid_fixtures.py`.

## Add a segmentation method

1. Write a class with `segment(self, raster: Raster) -> np.ndarray` in a new `core/<name>.py`
   (the `SegmentationMethod` protocol in `core/room_segmenter.py`): int32 labels, same shape as the
   raster, 0 for no room, rooms numbered 1..N consecutively in scan order, deterministic. Take its
   parameters in the constructor and a `log` callable; no I/O.
2. Copy the requirement-named tests of `test/test_room_segmenter.py` (two rooms, door width, open plan,
   no label on occupied or unknown, determinism, timing on 300 x 300) and make them pass.
3. `RoomTracker` and `RoomLabeler` need no change: they only see the label raster.

## Known limits and open questions

- `map_io.read_map` follows the thresholds of the file, except that pixel 205 (the `map_saver` unknown grey)
  is always unknown in non-negated maps; `write_map` writes occupied 0.65 and free 0.196, so `map_server` also keeps it unknown.
- Requirement gap for the room tracker node: `RoomTracker` can only match rooms when the previous and the new label
  rasters have the same shape. When the map grows (new shape) it logs a WARNING and every room gets a new
  index, losing labels. Architect to rule whether to match by world-coordinate centroid; not implemented.
- `MapDiff` distance is O(N * M) in occupied cells (see its docstring).

### Open questions (architect)

- `RoomLabeler`: the tie rule (keep current label), `min_votes` counting observations of the winning label,
  and vote inflation when the same object is detected repeatedly across frames (no de-duplication).
- `MapDiff`: which resolution to compare at when the two resolutions differ (now: the finer one).

## Exploration (optional and late)

`exploration_server` (`exploration_server_node.py`, core `ExplorationSession`) serves `/myRobot/explore` and
sends frontiers to Nav2 as `NavigateToPose` goals. It is NOT in any default launch; run it alone with
`ros2 launch vacuum_mapping exploration.launch.py [autostart:=true] [map_loaded:=false]`.
Assumptions not in the spec text: "frontiers seen" counts distinct frontiers (merged within 0.3 m), blacklisted
ones included; a frontier that Nav2 reaches but that is still a frontier is blacklisted after 3 reaches
(`max_reaches`, constructor argument, not a node parameter). The kill test (`test_exploration_kill.py`) uses a
stand-in for the supervisor watchdog (005-R34) until the supervisor handles `explore`.

## Not here yet

`odom_tf_bridge` (not needed: the bridge broadcasts the odometry TF), `odom_source:=laser`, the committed House map
under `maps/`, the check of the first odometry message against the recorded start pose (the odometry restarts at zero,
so `map_file` mode only warns), and passing `map_loaded` to `exploration_server` (not started by this launch).
The interfaces (`Room`, `RoomArray`, `Explore`, `SetRoomLabel`) are imported from `vacuum_interfaces`
(the nodes use them); `core/types.py` keeps plain-dataclass mirrors for the pure cores. `GridView` lives in the shared package `src/vacuum_grid` (no ROS); the
duplicate cell arithmetic of `Raster` is pinned to it by `test/test_grid_conventions.py` and can be merged later.
