# SLAM mapping in CoppeliaSim: validation of PR #95 (spec 003)

Local-only (Art. V). Date 2026-12-01. Code under test: `feat/slam` 22a528d plain-merged with `chore/sim-walls-solid`
(PR #99, solid House walls at run time). CoppeliaSim 4.10.0, GUI mode with the display off, free scene copy under `.sim/`,
robot model `myRobotLaserFixed.ttm`, bridges `sim_bridges.launch.py` (ground-truth odometry), Jazzy container
(`osrf/ros:jazzy-desktop-full`, `ROS_DOMAIN_ID=55`; Fast DDS refuses domains above 232),
`skeleton.launch.py with_ia368ii:=false with_wheel_bridge:=false with_teleop:=false mapping:=true sim_slowdown:=5 maps_dir:=/maps`.
Machine: load 2.7 to 3.3, llama-server up, real-time factor about 0.17. Raw maps and logs stay outside the repository.

Scripts: `slam_route_drive.py` (unstamped Twist 0.2 m/s and 0.6 rad/s on `/myRobot/mux/teleop`, steered on the simulator
ground truth, logs ground truth, odometry and the `map -> my_robot_odom` TF) and `slam_map_check.py` (map against the House walls).

## Re-run 2026-12-02 (feat/slam 7b19fb9 + main merged; `minimum_time_interval` 0.1 s robot time, `minimum_travel_heading` 0.1)

Same setup as above (Jazzy, own container, `ROS_DOMAIN_ID=77`, `sim_slowdown:=5`, ground-truth odometry, solid walls, 0.2 m/s),
real-time factor 0.163, GUI mode with display off, load 1.8 to 2.6, llama-server up, containers slammap-jazzy and vacdemo-jazzy
running. New driver `slam_planned_drive.py` (A* on the wall raster, stuck recovery that backs off and re-plans; it never fired in
these runs, so it is untested). Runs are fresh simulator + stack each; TF logged from the stack start.

**The fix did not remove the yaw jump.** `param get` confirms 0.5 s wall and 0.1 rad. The jump is identical in every run
(map -> my_robot_odom = (0.25, 0.18, 0.366) in ONE step, 43 to 56 s after start) and does not depend on the turn rate or on
loop closing:

| Run (route `turns`: 180 deg turn at the start, short legs) | Config | TF yaw | First TF step | Verdict |
|---|---|---|---|---|
| 2, 0.6 rad/s (also run 4) | repo (`minimum_travel_distance` 0.2) | 0 then 0.366 | 0.305 m at t+43 s | FAIL |
| 3, 1.0 rad/s | repo, `do_loop_closing: false` | 0 then 0.370 | 0.311 m at t+45 s | FAIL (not loop closure) |
| 5, 0.6 rad/s | `minimum_travel_distance` 0.02 | -0.0035 to 0 | none | PASS |
| fix10, 1.0 rad/s, full route | `minimum_travel_distance` 0.02 | -0.009 to 0.026 | 1 of 5.06 cm | PASS (marginal step) |

Evidence for the cause. The TF is exactly 0 (1e-20) during the whole turn, so slam_toolbox processed no scan while the robot turned
0 to 3.1 rad, although `minimum_travel_heading` is 0.1. The first processed scan comes after the robot translated about 0.2 m
(`minimum_travel_distance`), faces the opposite way to the only scan in the graph (180 degree field of view, no overlap), and the
matcher returns the edge of its search window: x 0.25 = half of `correlation_search_space_dimension` 0.5, yaw 0.366 about
`coarse_search_angle_offset` 0.349 + one fine step. With `minimum_travel_distance` 0.02 scans are processed during the turn and the
yaw stays within 0.01 rad. Ruled out: stamp skew (scan content vs ground truth 0.27 wall s = 0.03 rad while turning, odometry vs
ground truth under 0.02 rad, /tf and /scan arrive about 1 ms after their stamp, scans arrive at 6 Hz and odometry TF at 4.3 Hz),
scan misses (encoded `inf`, 1 %), laser offset (laser at the robot origin, scan fits the House walls with the ground-truth pose
within 0.03 rad), loop closure, turn rate. The earlier explanation (0.25 rad between processed scans) is refuted: scans are not
processed at all during the turn.

### Pass criteria

| Criterion | Repo config (run 2) | `minimum_travel_distance` 0.02, short route (fix10) | 0.02, full 5-room route (rooms6) |
|---|---|---|---|
| map -> odom yaw stays under 0.05 rad | FAIL 0.366 | PASS 0.035 range | FAIL 3.62 rad range after t+350 s (before: under 0.014) |
| No TF step above 5 cm | FAIL 0.305 m | PASS (one step 5.06 cm, marginal) | FAIL 147 steps, up to 1.49 m |
| Median occupied cell to House walls under 0.15 m, no alignment | FAIL 0.45 m (run 1 old config, full route: 0.45 m) | PASS 0.100 m (95 % of wall cells covered) | FAIL 0.45 m, p90 9.9 m |
| No double walls | not seen on the short route | not seen | FAIL, map smeared |
| 1.0 rad/s turns | FAIL (run 3) | PASS (fix10) | not run |
| At least 5 rooms incl. doorways | n/a | n/a | route covered livingroom, doorway, kitchen, hall, narrow room, east room (6 regions, 0 stuck events); `room_segmenter` found 4 rooms; the map is not usable |
| Loop closure on revisit | none logged | none | revisit at t+1000 s happened inside the diverged map: TF steps of 0.3 to 1.5 m at t+1012 to 1171 s, not a clean closure |

With the repo config the long route (run 1, 6 regions, 1153 s) gave occupied-cell median 0.45 m, 5 TF steps above 5 cm (largest 0.32 m),
yaw 0.346 to 0.366 throughout. The 0.02 setting fixes the onset but is not sufficient for a long route: rooms6 was good for
350 s, then diverged (yaw to 3.6 rad, steps of 1 to 1.5 m), with no loop-closure log lines (the log carries none) and 147 TF steps.
Likely remaining causes, not proven: scans processed every few millimetres in featureless or narrow spaces (kitchen to hall
transition, t+350 s) with the 180 degree field of view, false loop closures (`loop_search_maximum_distance` 3.0,
`loop_search_space_dimension` 8.0, response thresholds 0.35/0.45), no overlap after turning in doorways.

## For ros-dev (src/ not edited)

1. `src/vacuum_mapping/config/slam_toolbox.yaml:47` `minimum_travel_distance: 0.2` is the cause of the onset jump; 0.02 removes it
   (try 0.05 too). The comment at lines 45-46 claims the heading threshold covers turns; measured: no scan is processed during a turn.
2. `slam_toolbox.yaml:55-62, 70` (loop closing, `correlation_search_space_dimension`, `coarse_search_angle_offset`): next suspects for the
   divergence of the long route. A run with `do_loop_closing: false` over the full route has not been done.
3. Merge defect found while merging origin/main into this branch: `src/vacuum_bringup/launch/skeleton.launch.py:267` (`CoreNodeNames.perform`
   now ends with `dock_wiring.ManagerNames(names, 'core').perform(context)`) needs the dock launch arguments in the context, so
   3 tests of `test/test_skeleton_mapping.py:54-59` (`test_003_R26_core_manager_lists...`) fail with a minimal context
   (32 pass). Fix: add `dock_strategy`, `beacon`, `nav`, `with_sequencer` to `context_with` (line 25) with `ia368ii` / `ia368ii` / false / false.
   The resolution also keeps main's `topics.yaml` dock note and adds `mapping_launch` to the `sim_slowdown` forwarding note.

Raw maps and logs stay outside the repository (`~/vacuum_maps_val`). Scripts added: `slam_planned_drive.py`.

## Previous run (2026-12-01, kept for reference)

## Verdict

The mapping plumbing works; the map quality does not meet its purpose in this run. **SLAM corrupted a perfect odometry**:
the `map -> my_robot_odom` yaw went to 0.37 rad within 71 wall seconds, at the first in-place turn, and stayed between
0.33 and 0.39 rad. The saved map is a recognisable floor plan but rotated by about 20 degrees against the House, with
doubled walls in the kitchen after the second pass.

## Results

| Check | Result |
|---|---|
| Lifecycle (slam_toolbox, map_saver, room_segmenter) | all `active [3]` from start to end; lifecycle_manager_core "Managed nodes are active" |
| `/map` | published, 4 Hz scans, final 256 x 207 cells at 0.05 m (12.8 x 10.35 m, origin (-5.09, -1.96)) |
| `/myRobot/map/save` | `success=True, saved /maps/house.yaml`; `house.pgm` (values 0, 205, 254), `house.yaml` (trinary, thresholds 0.65 and 0.196), `house_rooms.yaml` written |
| Cells | occupied 3.5 %, free 31.4 %, unknown 65.2 % (known area 46.2 m2); unknown is 205 in the PGM, -1 on `/map` |
| Rooms | `room_segmenter` found 2 rooms (11.5 and 28.0 m2); the House has ten, only the livingroom, the doorway and the kitchen were driven |
| map -> odom TF | continuous, no gaps, but not stable: 6 steps above 5 cm (largest 0.30 m), x range 0.47 m, yaw range 0.39 rad; first (0, 0, 0), last (0.31, 0.11, 0.34) |
| Odometry versus ground truth | max 0.19 m (sampling lag), final 0.08 m: the input is good |
| Final SLAM pose versus ground truth | 0.24 m apart in the start frame |
| Occupied cells against the House walls (start-pose frame) | median 0.45 m, 19 % within 0.10 m |
| Same after the best rigid alignment (yaw -0.34 rad) | median 0.10 m, 56 % within 0.10 m, 38 % beyond 0.30 m (furniture, rays out of open doors, and gaps in the wall reference) |
| Wall cells inside the known area that have an occupied cell within 0.10 m | 36 % |
| Double walls | visible in the kitchen south wall (two parallel lines about 0.2 m apart) after the second pass at t+440 s (TF x jump of +0.2 m) |
| Loop closure | no loop-closure message in the log; TF steps at t+360, 420, 1302, 1320 and 1507 s (not matched to specific events) |
| `/myRobot/map/save` with `map_saver` killed (by PID) | answers in 3 s: `success=False`, `/map_saver/save_map is not available (nav2 map_saver runs in SLAM mode only)`; the node logs "save refused" |
| Same with `map_saver` deactivated | still saves (the nav2 save service stays up when inactive); not a defect |

## Route and what did not work

Start in the livingroom (3.33, -1.75, heading 0), doorway at x 2.9 to 3.8, y 0, kitchen east side up to y 4.2, back, and a
return to the livingroom (about 22 m, 3 driver runs, 16 legs reached). The robot stuck at (0.57, 1.4) in the kitchen west corner
for 15 minutes (something solid there, the laser reads 0.12 to 0.5 m on several beams; the leg of the first route towards
(0.5, 0.6) and the following ones were abandoned by the front-range check or the time limit), so the second pass of the kitchen was only the east side.
That run is not a clean loop and the numbers above are for this route only.

## Defects for ros-dev (all open, causes not proven)

1. `src/vacuum_mapping/config/slam_toolbox.yaml:41-42` with `vacuum_mapping/core/mapping_plan.py:67-71`: `minimum_time_interval`
   and `map_update_interval` are scaled by `sim_slowdown` (2.5 s and 10 s wall). With the real-time factor 0.17 (slowdown 6) and
   0.6 rad/s the robot turns 0.25 rad between processed scans, near `coarse_search_angle_offset` 0.349 (line 69), in a room
   whose first scans have little structure. The yaw error appears exactly during the first in-place turn. Suggest rerunning
   with `minimum_time_interval` 1.0 to 1.5 and `minimum_travel_heading` 0.1, or turning more slowly, to find out.
2. Same file, `use_scan_barycenter`, `do_loop_closing` and loop parameters (lines 49-70): no loop closure fired on the revisit of the
   doorway; the revisit instead produced a double wall.
3. `stack.log`: slam_toolbox "Message Filter dropping message ... timestamp earlier than all the data in the buffer" (4 times):
   bridge stamps are wall time while the TF buffer is 30 s; not shown to be the cause.
4. Not a defect of `/myRobot/map/save`: it is bounded (`room_segmenter_node.py:42, 261`) and refuses cleanly.

## Not covered

Lyrical, `map_file` mode, exploration, a second clean loop in the kitchen, parameter tuning, `/myRobot/map/room_labels` content
(published, not inspected). The wall reference raster is a slice of the wall mesh at z 0.2 m and has gaps.
Scene facts: the livingroom door leaf stands open at x 3.85, y -0.95 to -0.05; the kitchen island and stools fill
x 0 to 2.8, y 2.7 to 4.0. A script that read the meshes of many `/house` shapes through the Remote API wedged the simulator at 100 % CPU (read `/house/shelf` was the next one after the last answer); it had to be restarted once.
