# 003: Mapping

Status: draft for review · Target: 2026-11-22 (map and TF first, by 2026-11-18; they unblock spec 005) · Depends on: 001 · Used by: 004 (labels), 005 (map, TF, rooms), 007 (rooms in the interface)
Assignment module: 2 (exploration, SLAM, segmentation, labels). Core module: never cut (Art. IX.3). Inside the module, the cut candidates are listed under "Minimal version".

## Goal

Build, from the robot's own sensors in the *House* scene, an occupancy map; explore the house autonomously until no
reachable frontier is left; split the map into rooms with stable identifiers; and give each room a label, by rule from
detected objects or by the user. Decide which odometry feeds SLAM (Q-03). All of it on Jazzy and Lyrical.

## Out of scope

- Detection and the object ontology (spec 004); this spec only consumes object observations.
- The interface that shows or edits rooms (spec 007); this spec only provides the topics and the rename service.
- Navigation, coverage and escape (spec 005). Exploration reuses its Nav2 configuration (T510 of spec 005 owns `nav.launch.py`).
- Long-term localization on a saved map (AMCL). SLAM Toolbox stays in mapping mode (online, asynchronous).

## Minimal version and cut order inside the module (Art. IX.1)

1. Must have, the default path (decided by the project owner, 2026-11-13): map by teleoperation (SLAM Toolbox running while the user drives, map saved to disk), then room segmentation, then manual labels (`set_label`), then coverage (spec 005) on `map_file`. Odometry and TF, SLAM Toolbox, a map saved to disk, room segmentation, default labels, `map_file` mode.
2. Optional and late, decided by the project owner, 2026-11-13: autonomous frontier exploration (the `exploration_server` tasks with its supervisor rows and `explore_on_start`, 003-R09 to R15, R31, R32). The default is teleoperated mapping with `map_file`; spec 005 does not wait for exploration.
3. Next: the `set_label` service (manual label editing, 003-R23), default labels `room_<n>`.
4. Cut order inside the module, decided by the project owner, 2026-11-13, stated explicitly as: **labels, rf2o, exploration**. (a) first the automatic labels by object rules (003-R21, R22, tasks T307 and T314); (b) then the alternative odometry `odom_source:=laser` (003-R04, T321 to T323); (c) then autonomous exploration (T312, T315, T318, with 003-R09 to R15, R31, R32), only if time runs out later. Never cut: teleoperated mapping, segmentation, manual labels (`set_label`, 003-R23), `map_file`. Without automatic labels, labels are `room_<n>` or user-set.

## Decision of this spec (DECIDED by the project owner, 2026-11-13; to be recorded in spec 000 by the architect): odometry for SLAM (closes Q-03)

| ID | Proposal | Evidence and rationale |
|---|---|---|
| D-23 (**DECIDED**, project owner, 2026-11-13) | The default odometry source is the simulator pose published by the 2025S2 bridge on `/myrobot/odom` (`odom_source:=sim`). A thin node, `odom_tf_bridge`, turns it into the TF `odom -> base_link` if the 2025S2 node does not already broadcast it (Q-14). *(Architect note, 2026-11-29: the odometry frame is named `my_robot_odom`, not `odom`, see 003-R01; with the `vacuum_sim_bridge` bridges (D-27) the odometry node itself broadcasts `my_robot_odom -> base_footprint`, so `odom_tf_bridge` is not needed and is not implemented.)* The alternative, laser odometry (`rf2o`), is selectable by launch (`odom_source:=laser`) and is a cut candidate. | (1) `rf2o_laser_odometry` has **no entry** in `ros/rosdistro` `jazzy/distribution.yaml` and `lyrical/distribution.yaml` (checked 2026-11-13 on the `master` branch). Using it means a source build through `deps.repos` and an unverified port to Lyrical (Python 3.14, rclcpp of Lyrical). (2) `slam_toolbox` (2.8.5 / 2.10.0), `navigation2` and `robot_localization` do have entries on both. (3) Ground-truth pose is deterministic, which helps reproducible measurements and the training of spec 008. **Limit:** ground truth has no drift, so the map quality measured in the simulator is optimistic and says nothing about a real robot; the report shall say so. Not verified yet: the frame and origin of `/myrobot/odom` (world or start pose), covariance and rate (T302, T301). |

## Amendments to spec 001 required by this spec (not applied; for the architect)

`explore_on_start` defaults to `false`, so spec 001 holds unchanged until exploration exists. When the default becomes `true`, the architect must amend, in spec 001 itself and not by precedence: 001-R06 (an exception: with `explore_on_start` and `explored` false, CLEANING publishes EXPLORING instead of COVERING within 0.5 s); 001-R07 (stuck events in EXPLORING, not only COVERING and AUTODOCKING); 001-R08 (return to EXPLORING after the escape); 001-R21 (resume submode after an escape across a mode change). Until then the rows of the plan are exercised only with `explore_on_start:=true` in tests of spec 003. This is architect action A1; it is not a task of the four agents.

## Usage scenarios

1. **First run (optional, autonomous exploration; the default is to map by teleoperation, save, and restart with `map_file`).** The user starts the system with `explore_on_start:=true` (default is false, so spec 001 scenarios keep working) and no saved map. Mode CLEANING: the supervisor publishes EXPLORING, the robot explores, the map is saved, the rooms are segmented, `explored` becomes `true`, and the supervisor goes to COVERING (spec 005).
2. **Known map.** The system starts with `map_file:=maps/house.yaml`. `room_segmenter` segments the loaded map at start-up and publishes rooms and labels; no `explored` is needed and no exploration happens. While exploration is cut, `/myRobot/map/explored` has no publisher; the contract entry is marked `reserved` and the contract test tolerates a topic with no publisher, as for `mux/coverage` (T005/T022).
3. **Stuck while exploring.** A `StuckEvent` during EXPLORING: escape, then back to EXPLORING.
4. **Relabel.** The user renames `room_02` to "kitchen" by service; the name survives a new segmentation.

## Requirements (EARS)

Odometry and TF.

| ID | Requirement | Verification |
|---|---|---|
| 003-R01 | The system shall use a single odometry source for SLAM and Nav2, chosen by the launch argument `odom_source` (`sim` default, `laser`), with the same TF names in both: `map -> my_robot_odom -> base_link -> <sensor frames>` (`my_robot_odom` is the odometry frame name of the 2025S2 bridge and of the bridges of `vacuum_sim_bridge`; it is not renamed to `odom`). | launch_testing (TF tree) |
| 003-R02 | Where `odom_source:=sim` and the 2025S2 node does not broadcast the odometry transform (`my_robot_odom -> <base frame>`), `odom_tf_bridge` shall broadcast it from the pose and the `header.stamp` of each `/myrobot/odom` message. There shall be exactly one broadcaster of the transform whose parent is `my_robot_odom` at any time (with the `vacuum_sim_bridge` bridges that is `my_robot_odometry_node`, child `base_footprint`, and `odom_tf_bridge` is not started). | unit + launch_testing |
| 003-R03 | The launch shall publish the static transforms `base_link -> <laser frame>` and `base_link -> <camera frame>` from parameters whose values come from the scene (T301). The frame of `/scan` shall be the one declared in the parameter `scan_frame`. | launch_testing |
| 003-R04 | Where `odom_source:=laser`, the launch shall start `rf2o` (built from source, `deps.repos`) instead of `odom_tf_bridge`, without any change in the other nodes (Art. III.5). Cut candidate. | launch_testing + sim |

SLAM and map file.

| ID | Requirement | Verification |
|---|---|---|
| 003-R05 | The system shall run `slam_toolbox` online asynchronous in mapping mode with explicit parameters (Art. X.3): `odom_frame: my_robot_odom`, `map_frame: map`, `base_frame: base_footprint` (amended: the planar child of the odometry transform in the contract `tf` section, `my_robot_odom -> base_footprint -> base_link`, and the `footprint_frame` of the bridge profile; the `slam_toolbox` configuration is `vacuum_mapping/config/slam_toolbox.yaml`), `scan_topic: /scan`, `resolution: 0.05`, `max_laser_range` equal to the laser range measured in T301, `use_sim_time` per Q-13; it publishes `/map` (latched, `nav_msgs/OccupancyGrid`) and the TF `map -> my_robot_odom`. **Implemented (T311, T316), with limits:** `mapping.launch.py` (`skeleton.launch.py mapping:=true`) runs `slam_toolbox` with `do_loop_closing: false` (loop closing ON diverged in the simulator). Validated on Jazzy only (usable map, final pose error 0.02 m); the strict TF-step criteria are NOT met (13 steps above 5 cm, max 0.64 m) and it is untested in the simulator on Lyrical; see `vacuum_mapping/README.md`, "SLAM limits". `map_tf.launch.py map_source:=static` still publishes an identity `map -> my_robot_odom` (node `map_tf_static`) and `map_source:=slam` fails and points to `mapping:=true` (T328). | launch_testing |
| 003-R06 | When the argument `map_file` is set, the launch shall load that map with `nav2_map_server`, shall not start `slam_toolbox`, and shall broadcast a static `map -> my_robot_odom` computed from the start pose recorded with the map (003-R30), valid only for `odom_source:=sim`. In that mode `room_segmenter` shall segment the loaded map at start-up (003-R18), and, where `exploration_server` is present (optional), the launch shall pass `map_loaded:=true` to it; it is the only publisher of `explored` (003-R13). | launch_testing |
| 003-R07 | When `/myRobot/map/save` (service `std_srvs/Trigger`) is called, and when exploration ends, the system shall save the map to `maps/<map_name>.yaml` + `.pgm` with `nav2_map_server` and emit an INFO `Notification` `MAP_SAVED`. | node |
| 003-R08 | Needs simulator: after the exploration of 003-R10 and 003-R11, the map shall match a reference raster of the scene (exported by T301): median distance from each occupied cell of the map to the nearest occupied cell of the reference `<= 0.10 m`, and at least 90 % of the reference free area reachable by the robot marked free. The thresholds are initial. | sim (local) |

Exploration (optional and late, see the cut order; the default path is teleoperated mapping).

| ID | Requirement | Verification |
|---|---|---|
| 003-R09 | `FrontierFinder` shall return, from an occupancy grid and a robot position, the frontier clusters (known free cells with an unknown 8-neighbour, 8-connected clusters of at least `min_frontier_cells`, default 8), each with a centroid snapped to the nearest free cell with clearance `>= robot_radius_m`, ordered by a deterministic cost (distance to the robot minus `gain_weight` times cluster size), skipping the blacklisted ones. | unit |
| 003-R10 | When it accepts an `Explore` goal, `exploration_server` shall repeat: take the best frontier, send it as a `NavigateToPose` goal, and on abort or timeout (`frontier_timeout_s`, default 60) retry once and then blacklist it. | unit + node |
| 003-R11 | The goal shall succeed when no frontier remains; it shall return `success=false` with the partial map at `explore_timeout_s` (default 900 s) or when more than `max_blacklist_ratio` (default 0.5) of the frontiers seen are blacklisted; in that case it shall emit a WARN `Notification` `EXPLORATION_INCOMPLETE`. | unit |
| 003-R12 | When the goal is cancelled, the server shall cancel the Nav2 goal within 0.5 s and return. The server shall publish no velocity (Art. III.4; motion is on `mux/nav`). | node |
| 003-R13 | `exploration_server` shall be the only publisher of `/myRobot/map/explored` (`std_msgs/Bool`, latched, `max_publishers: 1` in the contract): `false` at startup, `true` when an `Explore` goal succeeds or when its parameter `map_loaded` is `true` (003-R06). | node |
| 003-R14 | While the mode is CLEANING, `explored` is `false`, the supervisor parameter `explore_on_start` is `true` (default **false** until the real exploration exists), `exploration_done` is false and the lock is off, the supervisor shall publish EXPLORING and send `/myRobot/explore`; on success it shall go to COVERING; on failure it shall go to COVERING with the partial map; on a `StuckEvent` it shall run the escape and return to EXPLORING (rows in the plan). With `explore_on_start` false the supervisor behaves exactly as in spec 001. | unit (`SubmodeMachine`) |
| 003-R15 | Needs simulator: on the *House* scene the exploration shall finish in at most 900 s (initial target) with at least 90 % of the reachable free area known, and the number of `StuckEvent`s and the time shall be recorded. | sim (local) |

Segmentation and labels.

| ID | Requirement | Verification |
|---|---|---|
| 003-R16 | `RoomSegmenter` shall turn an occupancy grid into a label raster: free space is eroded by `door_width_m / 2` (default door width 0.9 m, to be measured in T301), connected components with at least `min_room_area_m2` (default 2.0) become seeds, and every free cell takes the label of the nearest seed (multi-source breadth-first). It is deterministic. | unit |
| 003-R17 | On synthetic maps with `door_width_m` = 0.9 and the erosion radius 0.45 m, `RoomSegmenter` shall return 2 rooms for two rectangles joined by a 0.80 m opening (narrower than `door_width_m`), 1 room when the opening is 1.00 m, 1 room for an open rectangle, and no label on occupied or unknown cells. | unit |
| 003-R18 | `room_segmenter` shall run when `/myRobot/map/segment` (`std_srvs/Trigger`) is called, after each successful map save (003-R07), at start-up when `map_file` is set, and, where exploration is present, when `explored` becomes `true`; it shall publish `/myRobot/map/room_labels` (`nav_msgs/OccupancyGrid`, latched, same geometry as `/map`, value = `Room.index` of the room that owns the cell, 0 = no room, -1 = unknown) and `/myRobot/map/rooms` (`vacuum_interfaces/RoomArray`, latched). | node |
| 003-R19 | After a new segmentation, a new room shall keep the `index` (and so the `id`), `label` and `label_source` of the previous room with which it has the largest overlap, if that overlap is at least 50 % of the area of the new room (one-to-one matching, largest overlap first); other rooms get the next unused index. Indexes are never reused while the map is the same. | unit (`RoomTracker`) |
| 003-R20 | Every `Room` shall have `index` (integer from 1, the value in `room_labels`), `id` (`room_%02d` of the index), `label` (default equal to `id`), centroid, area in m2, and `label_source` (`default`, `rule`, `user`). | unit |
| 003-R21 | (Cuttable, first in the cut order.) `RoomLabeler` shall choose each room's label by weighted vote of object observations (class, x, y) located in that room, using a rule table `class -> label, weight` (file `config/room_rules.yaml`), with at least `min_votes` (default 2); otherwise it keeps the default label. | unit |
| 003-R22 | (Cuttable, first in the cut order.) The node shall feed `RoomLabeler` from the topic in `observations_topic` (default `/detections_markers`; adapter written after T903 of spec 009a and the ontology of spec 004), and only while the label is not set by the user. | node |
| 003-R23 | The service `/myRobot/rooms/set_label` (`SetRoomLabel`: `id`, `label`) shall set `label_source = user`, shall be persisted in `maps/<map_name>_rooms.yaml` and shall survive a new segmentation and a restart. An unknown `id` shall be rejected with `success=false`. | node |
| 003-R24 | Needs simulator: on the *House* scene, the number of rooms shall equal the number in the hand-labelled reference (T301), and each reference room shall be matched by a segmented room with IoU `>= 0.7` (initial). | sim (local) |

Cross-cutting.

| ID | Requirement | Verification |
|---|---|---|
| 003-R25 | `CoverRoom.room_id` (spec 005, 005-R16) shall be the `Room.id` of 003-R20; the cells of that room are those of `room_labels` equal to its `Room.index`. An empty `room_id` means the room under the robot (spec 005, 005-R16; consistent with `interfaces.md`). | node (with spec 005) |
| 003-R26 | Each node shall be a `LifecycleNode` under `lifecycle_manager_core` (Q-15 for `slam_toolbox`), shall log every transition and event, and shall publish telemetry at 1 Hz on `/myRobot/telemetry/<node>` (D-20). Logic shall live in pure Python classes without ROS imports (D-18, D-19). | unit + launch_testing |
| 003-R27 | `mapping.launch.py` shall run alone (Art. III.1), fed by a rosbag or by fakes (a fake `/scan` and `/myrobot/odom` publisher plus a saved map), and shall have a `launch_testing` test: with `map_file`, the rooms and labels topics appear and the `set_label` service works. | launch_testing |
| 003-R28 | `RoomSegmenter` shall process a 300 x 300 cell grid (15 m x 15 m at 0.05 m) in less than 2 s on the CI machine. | unit |
| 003-R30 | The map files shall record the start pose of the robot in frame `map` (x, y, yaw, in `maps/<map_name>_rooms.yaml`). When `map_file` is set, the launch shall build the static `map -> my_robot_odom` from that pose and shall check that the first `/myrobot/odom` (after `zero_at_first_message` if used) is consistent with the scene being reset to the same start pose; if the check cannot be done, it shall log a WARN that the static transform is valid only if the robot starts at the recorded pose. | unit (transform computation) + sim |
| 003-R31 | When `exploration_server` is deactivated or shut down gracefully while it has a Nav2 goal in flight, it shall cancel that goal before it stops; `frontier_timeout_s` bounds every frontier goal, which is cancelled on timeout. The crash case is handled by the supervisor watchdog of 005-R34 (cancel of all `/navigate_to_pose` goals within `nav_cancel_s` after `feedback_stale_s` without feedback), because the 0.5 s `twist_mux` timeout alone does not stop a live `controller_server`; the test is in T324 (cut with T312); `explore` feedback shall be published at 1 Hz or faster so that the watchdog works. | node + launch_testing |
| 003-R32 | When the supervisor cancels `explore` (for an escape) and sends it again, `exploration_server` shall keep its blacklist and the frontier counters, and shall not restart the `explore_timeout_s` clock, until the goal ends with success or failure. | unit + node |
| 003-R33 | The first accepted raster of the House scene shall be committed as `maps/house.pgm` and `maps/house.yaml` (with `maps/house_rooms.yaml`), without altering the House scene file (read-only, never committed). The committed raster is replaced only by an explicit acceptance (a reviewed change), never by a regeneration run. | inspection (file exists, `map_file:=maps/house.yaml` loads it in the 003-R27 test) |
| 003-R34 | Every regeneration run of the map shall be stored, without overwriting the committed raster or an earlier run, as `maps/history/house_<NNN>_<YYYYMMDD-HHMMSS>.pgm` and `.yaml` (`NNN` a running number from 001), together with a divergence report `house_<NNN>_<...>_report.md` against the committed raster (`maps/house.yaml`) with at least: pixel-difference percentage (cells whose class occupied, free or unknown differs, compared in the world frame over the union of the two extents, cells outside a map counting as unknown), differences in resolution, origin and size, the median occupied-cell distance of 003-R08 when computable, the route and parameters of the run, and the commit of the committed raster. The comparison shall be a pure function (`MapDiff`, no ROS, D-18). | unit (`MapDiff` on synthetic grids: identical, shifted origin, different resolution, extra wall) + sim (local) for the run |
| 003-R35 | **Explore from the skeleton (E1, 2026-12-03).** `skeleton.launch.py` shall expose `explore_on_start` (default `false`, the supervisor parameter of 003-R14) and, with `mapping:=true`, start `exploration_server` (through `mapping.launch.py with_exploration:=true`) and list it in `lifecycle_manager_core` after the map owner. The launch shall pass `map_loaded` (true with `map_file`, else false, 003-R06) and multiply `frontier_timeout_s` and `explore_timeout_s` by `sim_slowdown` (wall seconds inside the node, like the other wall-clock budgets). `explore_on_start:=true` without `mapping:=true` or `nav:=true` fails the launch with the reason. | unit + launch (built, never launched) |
| 003-R29 | Requirements 003-R01 to R03, R05 to R07, R09 to R14, R16 to R23, R25 to R28 and R30 to R34 shall hold on Jazzy and on Lyrical, with the same code and configuration. | CI (matrix) |

## Definition of done

- Unit, node and `launch_testing` tests of the requirements listed in 003-R29 passing on both distributions in CI.
- Simulator measurements recorded for R08, R15 and R24, with the thresholds used. The values marked "initial" are adjusted against them.
- D-23 and the answers to Q-13 to Q-16 recorded in spec 000 by the architect after review.
- A saved map of the House scene and its rooms file committed under `maps/` (003-R33; small files only; the House scene file itself is not versioned) and the history of regeneration runs with their divergence reports in `maps/history/` (003-R34). Decided by the project owner (2026-11-14): commit the first accepted raster and keep regenerating, to have a history of divergences between generated maps.

## Open questions (proposed, to be moved into spec 000 section 6)

- Timeouts in this spec (R10, R11, R31, R32) use the node clock: wall time unless Q-13 sets `use_sim_time`.
- Contract change order: this spec's changes are applied first, then those of spec 005; one serialized change each.
- Q-13: time source. Does the 2025S2 bridge publish `/clock` and are its stamps simulation time? It decides `use_sim_time` for SLAM Toolbox, Nav2 and TF. Needs T301 (simulator) and T302 (code).
  Answer for the `vacuum_sim_bridge` replacement (D-27; contract batch 2, from `src/vacuum_sim_bridge/README.md`): no
  `/clock` is published; message and TF stamps are the node clock (wall time); odometry velocities use the simulation
  time only for `dt`. So `use_sim_time` shall stay `false` on the bridges and on every consumer (SLAM Toolbox, Nav2, our
  nodes). The stock 2025S2 bridge is still unread.
- Q-14: does the 2025S2 odometry node already broadcast the odometry transform (`odom -> base_link` in the original wording; the frame is `my_robot_odom`, 003-R01)? Frame names, parent/child, pose in world or in the start frame, and message rate. Needs T302 (read `src/deps`, read-only) and T301.
  **Answered from code for the `vacuum_sim_bridge` replacement (D-27; proposal of contract batch 2, pending review;
  the stock node is still unread).** `src/vacuum_sim_bridge/vacuum_sim_bridge/odometry_node.py` and `profile.py`:
  `my_robot_odometry_node` publishes `/myrobot/odom` at `rate_hz` (20 Hz) with `header.frame_id = odom_frame` (default
  `my_robot_odom`, the 2025S2 name) and `child_frame_id = base_footprint`, and **broadcasts** the TF
  `odom_frame -> base_footprint` plus a static `base_footprint -> base_link` (z 0.08 m). With `odom_source: ground_truth`
  the pose is relative to the first sample (start frame, so `zero_at_first_message` is not needed). The scan and vision
  bridges broadcast the static `base_link -> laser_link` and `base_link -> camera_link` from the profile.
  Consequences (the `tf` section of `topics.yaml`): (a) the bridge parameter `odom_frame` keeps its default `my_robot_odom` (not renamed to `odom`), so the
  tree is `map -> my_robot_odom -> base_footprint -> base_link -> {laser_link, camera_link}`, which satisfies 003-R01;
  (b) with these bridges `odom_tf_bridge` is **not** started, otherwise `base_link` would get a second parent
  (003-R02, one broadcaster); (c) the mapping launch does not publish `laser_to_base_xyz_rpy` / `camera_to_base_xyz_rpy`
  while these bridges run (003-R03 is met by the bridges, with `scan_frame: laser_link`). The mapping argument
  `odom_source` (`sim`, `laser`) is not the bridge parameter of the same name (`ground_truth`, `wheels`): `sim` means
  the bridge runs with `ground_truth`.
- Q-15: does the `slam_toolbox` release on each distro offer a lifecycle variant of its node that `lifecycle_manager_core` can manage (Art. III.2)? If not, it is accepted as a third-party plain node and documented as an exception. **Answered (T311, PR #95):** `mapping.launch.py` starts `slam_toolbox` as a `LifecycleNode` (`async_slam_toolbox_node`) under `lifecycle_manager_core`; `src/vacuum_mapping/README.md` records it as a lifecycle node on Jazzy (2.8.5) and Lyrical (2.10.0) (versions taken from that README, not re-verified here). Running it in the simulator was done on Jazzy only (`tools/sim_bench/SLAM_SIM_VALIDATION.md`, round 4); Lyrical was not run in the simulator.
- Q-16: availability of `python3-scipy` (used by `RoomSegmenter`) through rosdep on Ubuntu 24.04 and 26.04 with Python 3.12 and 3.14. Not verified; T304 checks. Fallback: `python3-opencv`, or a numpy-only distance transform.
