# SLAM mapping in CoppeliaSim: validation of PR #95 (spec 003)

Local-only (Art. V). Date 2026-12-01. Code under test: `feat/slam` 22a528d plain-merged with `chore/sim-walls-solid`
(PR #99, solid House walls at run time). CoppeliaSim 4.10.0, GUI mode with the display off, free scene copy under `.sim/`,
robot model `myRobotLaserFixed.ttm`, bridges `sim_bridges.launch.py` (ground-truth odometry), Jazzy container
(`osrf/ros:jazzy-desktop-full`, `ROS_DOMAIN_ID=55`; Fast DDS refuses domains above 232),
`skeleton.launch.py with_ia368ii:=false with_wheel_bridge:=false with_teleop:=false mapping:=true sim_slowdown:=5 maps_dir:=/maps`.
Machine: load 2.7 to 3.3, llama-server up, real-time factor about 0.17. Raw maps and logs stay outside the repository.

Scripts: `slam_route_drive.py` (unstamped Twist 0.2 m/s and 0.6 rad/s on `/myRobot/mux/teleop`, steered on the simulator
ground truth, logs ground truth, odometry and the `map -> my_robot_odom` TF) and `slam_map_check.py` (map against the House walls).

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
