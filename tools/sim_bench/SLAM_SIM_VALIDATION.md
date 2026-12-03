# SLAM mapping in CoppeliaSim: validation of PR #95 (spec 003)

Local-only (Art. V). Date 2026-12-01. Code under test (round 1, superseded): `feat/slam` 22a528d plain-merged with `chore/sim-walls-solid`; the current verdict is round 4 on `feat/slam` d8fc6cc, see the next section
(PR #99, solid House walls at run time). CoppeliaSim 4.10.0, GUI mode with the display off, free scene copy under `.sim/`,
robot model `myRobotLaserFixed.ttm`, bridges `sim_bridges.launch.py` (ground-truth odometry), Jazzy container
(`osrf/ros:jazzy-desktop-full`, `ROS_DOMAIN_ID=55`; Fast DDS refuses domains above 232),
`skeleton.launch.py with_ia368ii:=false with_wheel_bridge:=false with_teleop:=false mapping:=true sim_slowdown:=5 maps_dir:=/maps`.
Machine: load 2.7 to 3.3, llama-server up, real-time factor about 0.17. Raw maps and logs stay outside the repository.

Scripts: `slam_route_drive.py` (unstamped Twist 0.2 m/s and 0.6 rad/s on `/myRobot/mux/teleop`, steered on the simulator
ground truth, logs ground truth, odometry and the `map -> my_robot_odom` TF) and `slam_map_check.py` (map against the House walls).

## Verdict (round 4, 2026-12-02, `feat/slam` d8fc6cc plain-merged; shipped defaults, no overrides)

**Usable result (strict criteria not validated):** with the shipped defaults (`minimum_travel_distance` 0.05, `do_loop_closing` false, `correlation_search_space_dimension` 1.0) the
16-waypoint, 1223 s route gives a usable map: occupied-cell median 0.10 m to the House walls without alignment, no double walls, final SLAM pose 0.02 m
from the ground truth, `/myRobot/map/save` works. **Not validated:** the strict TF criteria (yaw range under 0.05 rad and no step above 5 cm): the
`map -> odom` TF still has a transient excursion at the north dead end of the narrow room (t+378 to 396 s), now up to 0.64 m (the window is 1.0 m, so
the matcher pick moved from 0.25 m to 0.8 m), and it returns to 0 by t+399 s. **Loop closing on is harmful** here: the same route diverges
(yaw 1.35 rad, steps up to 2.4 m, median 0.46 m), so it must stay off. Where: CoppeliaSim 4.10.0 (GUI mode, display off, solid walls), Jazzy only,
ground-truth odometry, sim_slowdown 5 (real-time factor about 0.17), 0.2 m/s and 0.6 rad/s, one run per configuration. Limits: no real
odometry (wheel slip), no Lyrical, one route, the segmenter finds 2 regions, not the rooms driven.

Setup: own container `slamval-jazzy`, `ROS_DOMAIN_ID=77`, fresh simulator per run (`tools/sim.sh stop` + `start`), route `rooms` (`slam_planned_drive.py`, 0 stuck events),
`slam_params_file` left empty in run A (installed `slam_toolbox.yaml` read back: 0.05, false, 1.0); run B used a copy with `do_loop_closing: true` through `slam_params_file`.
Load 1.5 to 2.8, llama-server up. Maps and logs: `~/vacuum_maps_val/r4_head_default.*`, `r5_head_loop_on.*`.

| Criterion | Run A: shipped defaults (closing off) | Run B: `do_loop_closing` true |
|---|---|---|
| map -> odom yaw range under 0.05 rad (up to 0.1 accepted) | FAIL 0.190 rad (transient, back to -0.013 at the end) | FAIL 1.353 rad |
| No TF step above 5 cm | FAIL 13 steps, largest 0.642 m (11 of them t+380 to 396 s, then 0.066, 0.062, 0.092, 0.051 at t+480 to 697 s; 0.185, 0.172 at t+898 to 902 s) | FAIL 67 steps, largest 2.41 m |
| Median occupied cell to House walls, no alignment, under 0.15 m | PASS 0.100 m (p90 1.10 m; 54.5 % within 0.10 m) | FAIL 0.461 m (p90 1.75 m) |
| Wall cells in the known area with an occupied cell within 0.10 m | 89.2 % | 59.3 % |
| No double walls | PASS (image) | FAIL (smeared, known area 94.7 m2 against 65.5 m2) |
| `room_segmenter` regions | 2 (12.5 and 46.1 m2) | 3 (of a distorted map) |
| Rooms covered by the route | 6 of the 10 House rooms (livingroom, doorway, kitchen, hall, narrow room, east room) | same |
| 0.25 m step at t+350 s | not present (TF 0.05 m at t+350 s); the matcher event moved to t+378 s | n/a |
| Final SLAM pose against ground truth | 0.02 m | 2.0 m (divergence from t+385 s, then 2.41 m step at t+682 s) |
| Map saved with `/myRobot/map/save` | `success=True` | `success=True` |

**Reading.** The widening of the window from 0.5 to 1.0 m removed the fixed 0.25 m step but not the cause: in the long featureless wall of the narrow room, after the
robot turns at its north end (3.5, 4.4), the scan matcher takes a candidate at the window edge (x +0.24 m at t+380 s, then -0.4, -0.7 and -0.8 m at t+384 to 390 s) and the
next scans pull it back (-0.04 m at t+396 s). The map is not corrupted because the local matcher recovers; with closing on, the same event is turned into a permanent
correction (one false closure or more: 3 m class jumps at t+682 s) and the map diverges. The `rooms` count (2) is a segmenter limit (known area 65 m2 with doors only partly seen
as passages), not a SLAM failure; the run did drive 6 rooms.

**Likely causes for ros-dev** (`src/` not edited):

1. `src/vacuum_mapping/config/slam_toolbox.yaml:69` (`correlation_search_space_dimension: 1.0`): the excursion now reaches 0.8 m, i.e. most of the window. A larger window lets a corridor-aliased
   match win; going back to 0.5 or lower plus the 0.05 travel distance is the next trial (this round: 0.05 and 1.0 together was not tested against 0.05 and 0.5 with closing off, which is round 3 run 3 with closing on).
2. `slam_toolbox.yaml:63` (`do_loop_closing: false`): keep it off; run B confirms the earlier finding on closing with the new 1.0 window. The closure parameters at lines 64 to 68 and 72 to 74 (guessed 0.5/0.6) are
   not enough protection against the corridor false match.
3. `slam_toolbox.yaml:51-52`: `minimum_travel_heading` does nothing here (turns add no scan); the excursion happens when the first scans after a turn in a featureless corridor are processed.
4. `src/vacuum_bringup/launch/skeleton.launch.py:115, 290`: `slam_params_file` is now declared and forwarded; confirmed working (run B read back `do_loop_closing: true`). The merge of origin/main and
   feat/slam was clean (no conflict, nothing lost in `skeleton.launch.py`); the dock wiring test defect in `test_skeleton_mapping.py` was not re-run here.
5. Stack log: slam_toolbox "Message Filter dropping message ... earlier than all the data in the transform cache" once at the end of run A (bridge stamps vs TF buffer); no effect seen.

Scripts changed: `slam_val_up.sh` (domain from `SLAM_VAL_DOMAIN`, default 77), `slam_val_run.sh` (`default` as the loop argument leaves the shipped file unchanged).

## Third round 2026-12-02 (feat/slam 162d747 plain-merged; `minimum_travel_distance` 0.02, `scan_buffer_size` 100, loop chain 50, loop responses 0.5/0.6)

Same setup as the earlier rounds (Jazzy, own container `slamval-jazzy`, `ROS_DOMAIN_ID=91` (the helper scripts now default to 77, override with `SLAM_VAL_DOMAIN`), `sim_slowdown:=5`, ground-truth odometry, solid walls,
0.2 m/s and 0.6 rad/s, GUI mode with display off, fresh simulator per run, load 1.7 to 2.6, llama-server up). Route `rooms` of
`slam_planned_drive.py` (16 waypoints, about 1240 wall s, 0 stuck events, so the stuck recovery still never fired). The parameters were overridden
with `slam_params_file:=/out/slam_NAME.yaml` on the command line of `skeleton.launch.py` (it reaches the included `mapping.launch.py`; `src/` is
untouched) and read back with `ros2 param get`. Times are wall seconds from the stack start (driving starts at about +45 s, as in round 2).
Scripts added: `slam_val_up.sh`, `slam_val_run.sh`, `slam_graph_dump.py`, `slam_spot_turn.py`. Maps and logs: `~/vacuum_maps_val/r*`.

| Criterion | Run 1: `do_loop_closing` true, 0.02 | Run 2: `do_loop_closing` false, 0.02 | Run 3: true, `minimum_travel_distance` 0.05 |
|---|---|---|---|
| map -> odom yaw range under 0.05 rad | FAIL 0.937 | FAIL 0.097 (marginal, drift to 0.08 at t+387 s) | FAIL 0.059 (marginal) |
| No TF step above 5 cm | FAIL 15 steps, largest 3.07 m | FAIL 14 steps, largest 0.247 m (all at t+365 to 390 s but one at t+482 s) | FAIL 4 steps, largest 0.244 m (t+354 to 368 s, one at t+1072 s) |
| Occupied-cell median to House walls, no alignment, under 0.15 m | FAIL 0.450 m (p90 9.9 m) | PASS 0.100 m (p90 1.1 m) | PASS 0.050 m (p90 1.15 m) |
| Wall cells in the known area with an occupied cell within 0.10 m | 56.8 % | 88.9 % | 98.0 % |
| No double walls | FAIL, smeared map | PASS (image) | PASS (image) |
| `room_segmenter` regions | 4 (of a garbage map) | 2 | 2 (the House has ten; 6 to 11 components under 2 m2 dropped, known area 63 to 66 m2) |
| Loop closure on revisit (closing on) | no message in the log, none distinguishable | n/a (closing off) | no message in the log (see below) |
| Final SLAM pose against ground truth | 5.9 m off | 0.02 m | 0.04 m |

**Findings.**

1. With closing on and 0.02 m, the long route diverges again, at t+665 s: a TF step of 3.07 m while the robot, at the far end of the east room
   (5.16, 3.52), turns in place (heading 2.9 to -2.6), then 11 steps of 0.3 to 1.2 m and a yaw walk to 0.94 rad in 25 s. It is the second dead end of the
   route; the first one (north end of the narrow room, (3.6, 4.4), return at t+365 to 380 s: this is the "t+350 s kitchen to hall" transition of round 2)
   gave a 0.24 m step in run 1 and did not diverge. Nothing in the log marks a loop closure; the 3 m jump is the signature of a false match, but the
   graph was not captured at that moment, so the cause (closure or local matcher) is not proven by run 1 alone.
2. With closing off (run 2) the same 1240 s route does not diverge: yaw within 0.097 rad, final pose 0.02 m from the truth, clean map. That makes the loop
   closer, not the local matcher, the cause of the divergence at 0.02 m. Run 3 shows it is also the combination: `minimum_travel_distance` 0.05 with
   closing on passed the east-room dead end and ended 0.04 m from the truth, but one run does not prove 0.05 is robust.
3. At the north dead end (t+354 to 390 s in every run) the matcher steps the map by 0.24 to 0.25 m in x, with or without closing, with 0.02 or 0.05:
   0.25 m is half of `correlation_search_space_dimension` (0.5). The map then stays 0.1 to 0.3 m off for the rest of the route (the ground truth moved
   less than the window: the matcher is fooled by the long featureless corridor walls, which slide along the scan). It breaks the 5 cm TF step rule in all three runs;
   the 0.1 m median distance in run 2 and 0.05 m in run 3 show the map itself stays aligned.
4. The strict yaw (0.05 rad) and step (5 cm) criteria are not met by any run; run 2 and run 3 are within 0.1 rad and 0.25 m.

**Perfect on-the-spot turn.** It does NOT trigger a scan. `slam_spot_turn.py` with `minimum_travel_distance` 0.5, `minimum_travel_heading` 0.1 (the
shipped value): two turns of 3.5 rad each (7 rad, 70 times the heading threshold) added 0 nodes (graph: 1 node, the first scan, read 10 s after the turns; the
ground-truth odometry drifted 140 mm in the second turn, below 0.5). So `minimum_travel_heading` is ineffective in this slam_toolbox build and scans during
a turn are only processed when the pose of the turning robot drifts by `minimum_travel_distance`: here the odometry drifts about 0.14 m in a 3.5 rad
turn (the pivot is not at the odometry point), which is why 0.02 and 0.05 work and 0.2 does not. A robot turning exactly about its odometry point would
produce no scans. Not tested: any heading-triggered setting (there is none in slam_toolbox's parameter list that this run found).

**Loop closure evidence.** No log line names a closure (`grep -i loop` only matches file names). The pose graph (`slam_graph_dump.py`, edges minus nodes
minus 1) had 179 edges beyond the chain in run 1 (1024 nodes), 435 in run 2 (closing off, 1008 nodes) and 46 in run 3 (397 nodes), so the count includes the
local scan-to-scan links and does not tell closures apart. Run 3's revisit of the livingroom ended with a step-free TF, consistent with, but not proof of, a
correct closure. A clean closure test needs the graph captured before and after a revisit, or the `/slam_toolbox/graph_visualization` edges between nodes far
apart in index.

**Defects for ros-dev** (`src/` not edited):

1. `src/vacuum_mapping/config/slam_toolbox.yaml:51` (`minimum_travel_distance: 0.02`): the comment at lines 45 to 50 already says heading does not trigger scans; confirmed
   above. With closing on this value diverged on the long route (run 1); 0.05 passed one run. Keep the comment, and do not rely on a heading trigger.
2. `slam_toolbox.yaml:61-66` (loop closing and the guessed 0.5/0.6 responses): the only run that diverged had closing on; the same route with `do_loop_closing: false`
   did not. Candidate: raise `loop_match_minimum_response_fine`, shrink `loop_search_maximum_distance` (3.0), or ship closing off until a clean closure is shown.
3. `slam_toolbox.yaml:67` (`correlation_search_space_dimension: 0.5`): the 0.24 to 0.25 m steps in all runs equal half of this window; a larger window or
   a larger `minimum_travel_distance` (0.05 reduced the steps from 14 to 4) would be the next trial.
4. `src/vacuum_bringup/launch/skeleton.launch.py:286` (`mapping_include`): `slam_params_file` is not in the forwarded tuple `('map_file', 'map_name', 'maps_dir', 'sim_slowdown')`; the command-line
   argument reached `mapping.launch.py` anyway (the value was read back), so it works only by launch-context leakage. Not a failure, but not declared in the contract of the skeleton.
5. The merge defect of the earlier round (3 tests of `test_skeleton_mapping.py`) was not re-run here; the conflict of `skeleton.launch.py` with origin/main
   (lines 267 and 314) was resolved by taking the 162d747 side (`CoreNodeNames.names` plus `dock_wiring.ManagerNames`), the file still parses.
6. Tool note: `stopSimulation` on a running scene hangs the Remote API (hit once more); every run used `tools/sim.sh stop` + `start` + `bridge_live_setup.py`.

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

## History: rounds 1 to 3 (all superseded by the round 4 verdict at the top; kept for reference)

> **Superseded by round 4.** The statements below describe earlier code (`minimum_travel_distance` 0.2, then 0.02) and
> earlier conclusions. In particular the conclusion that the map does not meet its purpose, and the cause given for it,
> are not the current verdict.

### Round 1 verdict (superseded)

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
