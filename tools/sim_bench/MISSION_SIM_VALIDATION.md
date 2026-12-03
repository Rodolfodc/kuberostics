# Mission rehearsal in the House scene

Local-only measurements (Art. V), 2026-12-03. Jazzy only (Lyrical not run). Evidence folder: **local, not committed**, at
`/home/rodolfo/Documents/projeto_final_ia386ii/mission-run/` (one `logs_<run>/` per run; raw logs, CSVs and maps are gitignored; the
worktree `.sim/mission-run` is a symlink to it). Paths in the evidence columns below are relative to that folder.

## What is autonomous now, and what is not

The demo has to run by itself. From the second round on, **no joystick, no teleop, no assist script and no synthetic `StuckEvent`
exists in this directory** (`mission_exit_pocket.py`, `mission_inject_stuck.py`, `mission_provoke_stuck.py` and `mission_run_b.sh`
were deleted). What a run contains:

- ONE operator command: `start` (the `StartStop` service of IA368II, the button of the real robot).
- ENVIRONMENT actions only, by `mission_scene_events.py` (Remote API, scene only): a low box is put on the floor in front of the robot
  while it covers, and picked up again after the escape.
- Everything else is the stack: undock, coverage, stuck detection, supervisor escape, low-battery return, docking, charging.
  The verdict script counts the messages that reached the `teleop` mux input: **0 in every run below**.

| Stage | Autonomous? | Result (latest clean run `logs_auto7_e2e`, see the run list) | Defect |
|---|---|---|---|
| 1 Boot | yes | PASS | - |
| 2 Undock | yes | PASS; in 1 of 3 runs the first goal aborted (TF extrapolation), the supervisor's retry succeeded | A1b |
| 3 Coverage | yes | PASS in 5 of 6 runs; FAIL in 1 (`logs_auto3_e2e`): the first waypoint fails in the pocket and `CoverRoom` aborts, the robot returns to the dock | D3 (intermittent) |
| 4 Stuck, REAL | yes | PASS (3 of 3 runs that reached the box): real `stuck_detector` WARN, `StuckEvent` from that node only | - |
| 5 Escape, supervisor | yes | PASS (3 of 3): ESCAPING, scripted `Escape` SUCCEEDED in 18 to 19 wall s, back to COVERING | - |
| 6 Low battery, return to dock | yes | PASS (4 of 4 that reached it): `BATTERY_LOW_DOCK` at 0.50, `DockRobot` first attempt | D2 not seen |
| 7 CHARGING, CHARGED | yes | PASS (4 of 4) | - |
| Policy pass (`strategy:=policy`) | not run in this round | see the first rehearsal, `logs_run9_policy` (synthetic event, assisted) | - |

Not autonomous, honestly: the first rehearsal (round 1, below) used the pocket-exit assist and the synthetic `StuckEvent`; its numbers
are kept only as history. The `start` command is an operator action. The policy stage, Lyrical and `dock_strategy:=ia368ii` were not run.

## Run list (this round)

| Run | What | Outcome |
|---|---|---|
| `logs_auto1_main` | current main, no obstacle, stock stack | whole cycle autonomous: undock (retry), coverage, battery 0.50 at 297 wall s, dock, CHARGED. First undock goal aborted (A1b) |
| `logs_auto2_stuck` | box dropped at 62 s wall | box -> real `StuckEvent` at 97.8 s -> escape 18 s -> COVERING -> box removed -> battery -> dock -> CHARGED. Stages 1 to 7 PASS |
| `logs_auto3_e2e` | `demo-sim.sh auto` from a stopped simulator | D3 reproduced: `CoverRoom` ABORTED 27 s after COVERING (`RegulatedPurePursuitController detected collision ahead`, patience exceeded), supervisor returned to the dock, CHARGED. Box never placed (robot never drove away) |
| `logs_auto4_e2e_sim_api_hang`, `logs_auto5_e2e_sim_api_hang` | `demo-sim.sh auto` | the simulator's Remote API stopped answering right after `resume`/`display off` (simulator at 100 % CPU, `Resource temporarily unavailable` from the bridges); no mission. Intermittent, 2 of 7 starts, another agent was running a Lyrical test container (4 CPUs) at the same time; cause not isolated. Recovery: `demo-sim.sh auto` again |
| `logs_auto6_e2e` | `demo-sim.sh auto`, end to end | stages 2 to 7 PASS; boot row FAIL is a recorder race (the recorder started after `start`; fixed in `demo-sim.sh run`, which now waits for the recorder) |
| `logs_auto7_e2e` | `demo-sim.sh auto`, end to end, after the fixes | see the table of the final report in the PR body |

Machine state: CoppeliaSim 4.10.0 in GUI mode with the display off (`SIM_HEADLESS=0`, display disabled after start), House copy,
`myRobotLaserFixed.ttm`; real-time factor about 0.17 (sim 90.6 s in 521 wall s); `sim_slowdown` 11; container `mission-jazzy`
(`nav2dev:jazzy`, 4 CPUs, ROS domain 93); host load 1.5 to 2.5 with llama-server, k3d and, part of the time, another agent's test
container. 32 cores, 30 GB.

## Battery without patching third-party code

The IA368II `myrobot_server` drains 0.002 per 0.2 s timer tick in CLEANING (hard-coded, `myrobot_server.py` lines 153 to 156), on
WALL time: 1 %/s, so about 23 s of coverage per charge at the slowdown that this simulator needs. Nothing is patched any more
(`BATTERY_DRAIN_SCALE` and every script that applied it are gone).

| Route | Verdict | Evidence |
|---|---|---|
| A ROS parameter of `myrobot_server` that scales the drain | does not exist | `ros2 param list /myrobot` prints only `start_type_description_service` and `use_sim_time` (`logs_auto*/battery_clock.log`); the source declares no parameter |
| Launch remapping | does not apply (a rate, not a topic) | - |
| Supervisor `battery_dock_threshold` (default 0.5) | exists, does not help | declared in `supervisor_node.py:71`, read once at `on_configure` (line 104), no parameter callback, not exposed by `skeleton.launch.py`: it cannot be changed from the launch or at run time without editing `src/`. Raising it SHORTENS coverage; lowering it toward the hard-coded IA368II `BATTERY_LOW` 0.25 would lengthen it by at most 1.5x |
| `use_sim_time` of that one node | **works, used** | the node's timer then follows `/clock`; `mission_clock.py` publishes `/clock` from the simulation time and `ros2 param set /myrobot use_sim_time true` is run once at start (`mission_stack.sh`). Measured: battery 1.00 to 0.50 in 50 simulation s = 290 wall s (0.17 %/wall s against 1 %/wall s stock), 1 %/sim s |

Side effects: only `/myrobot` is on `/clock`, every other node stays on wall time; the charge time follows simulation time too
(0.5 to 1.0 in 25 sim s, 135 wall s); `/clock` is a local bench topic, not in `topics.yaml`. If the orchestrator prefers the stock
behaviour, `BATTERY_SIM_TIME=0` restores it (a stock run then needs a forced scenario).

## Real stuck, by acting on the scene

Design (`mission_scene_events.py`): when the supervisor reports CLEANING/COVERING and the robot has driven 1 m from the dock, a static,
respondable box 0.12 x 0.40 x 0.08 m is created 0.32 m ahead of the robot centre in its direction of travel, then removed after the
escape. It is **below the laser plane** (z 0.24; the costmap has only the `/scan` source), above the chassis underside (0.03) and the
wheel axle (0.05): Nav2 does not see it and keeps pushing, the stuck_detector sees command without motion. A laser-visible box would
make Nav2 abort the waypoint first (run 7 of round 1).

Evidence, `logs_auto2_stuck` and `logs_auto6_e2e`: robot stationary for 30 wall s at 0.25 m/s commanded, no wall within 0.5 m
(`samples.csv` columns 3, 4, 15, 17); `stuck_detector` WARN "stuck: 33.25 s of command with translation 0.030 m" (`skeleton.log:496`,
`:452`), window 33 s = 3 s x slowdown 11, well below the Nav2 progress checker (165 s); `ros2 topic info -v /myRobot/stuck`: one
publisher, `stuck_detector` (`stuck_provenance.txt`); `StuckEvent` row with `scan_beams=452` (the synthetic one had 0); then
`CLEANING/ESCAPING`, `Escape` goal (cause NO_PROGRESS), reverse 0.19 m, turn, "front clear (0.72 m)", `ESCAPING -> COVERING (escape
succeeded)` in 18 to 19 wall s, coverage resumes.

Limits: the obstacle is a low object (a toy, a door stop), not furniture; the House furniture, doors and roof are still not solid
(only `/house/walls`). Making one furniture piece solid would be seen by the laser, so it tests Nav2 avoidance, not the detector.

## Defects for ros-dev (no source changed here)

| # | Defect | Reproduction | Log |
|---|---|---|---|
| D2 | Dock approach after Nav2 staging aborts with "Collision detected" when the robot arrives with a lateral error of a few centimetres in the 0.6 m pocket, then spins until `dock_approach_timeout`; the supervisor's second attempt succeeded. Intermittent: not seen in the 4 docks of this round | battery interrupt right after the undock (stock drain) or `DockRobot` from near staging with 0.07 m lateral error | `logs_run3/skeleton.log` lines 508 to 520 and :1124 ("Timed out resetting dock approach") |
| D3 | After the undock the robot faces the dock, 1 m out; the first coverage waypoint fails (`RegulatedPurePursuitController detected collision ahead`, patience exceeded), more waypoints are skipped, `CoverRoom` fails and the supervisor returns to the dock. **Intermittent on current main**: 1 of 3 unaided runs (`logs_auto3_e2e`), the round-1 runs failed every time; the same start pose passed in `logs_auto2_stuck` and `logs_auto6_e2e` | same start, no assist | `logs_auto3_e2e/skeleton.log` around :321 to :338, `logs_run4_stock_cover_fail` |
| A1 | `sim_slowdown` 5: undock `FAILED_TO_CONTROL` ("Lookup would require extrapolation into the future"): configuration artifact, use slowdown >= 1/RTF with margin (11) | `SLOWDOWN=5 demo-sim.sh stack` | `logs_run1_slowdown5` |
| A1b | The same error at slowdown 11, once in 7 undocks (`logs_auto1_main`, 11.8 s into the first undock goal); the supervisor retried after 3 s and the second goal succeeded | restart repeatedly | `logs_auto1_main/skeleton.log` :269 to :277 |
| D4 | One bring-up hang in round 1: `lifecycle_manager_core` stuck at "Configuring stop_guard" for 65 s; not seen in this round (7 starts) | restart repeatedly | `evidence_defects/D4_core_startup_hang_skeleton.log` |
| M1 | A map authored in the world frame with a non-identity static `map -> my_robot_odom` fails the dock staging goal: the map has to be in the odometry-start frame (robot docked at the origin) | static transform + world-frame map | `logs_run2_world_frame_map` |
| S1 | Simulator Remote API stops answering (100 % CPU) right after `resume` and `display off` in 2 of 7 starts | `demo-sim.sh auto` | `logs_auto4_e2e_sim_api_hang`, `logs_auto5_e2e_sim_api_hang` |

## Setup

| Item | Value |
|---|---|
| Scene | House copy of `tools/sim.sh`, `myRobotLaserFixed.ttm`, charging base at (4.10, 5.386), robot docked at (4.10, 5.216), `/house/walls` solid (`solid_walls.py`) |
| Stack | `skeleton.launch.py nav:=true with_sequencer:=true map_tf:=true real_nodes:=true with_ia368ii:=true wheel_bridge:=vacuum dock_strategy:=opennav beacon:=sim sim_slowdown:=11`, ground-truth odometry |
| Map | kitchen only (`dock_scene_map.py`, rectangle x 0.8..4.38, y 2.0..5.0), re-expressed in the odometry-start frame (`mission_map_rotate.py`), dock pocket opened (`mission_map_open_pocket.py`); the rectangle edges are virtual walls |
| Image | `nav2dev:jazzy` = `osrf/ros:jazzy-desktop-full` + `navigation2`, `nav2-bringup`, `opennav-docking`, `slam-toolbox`, `robot-localization`, `twist-mux`, `vision-msgs`, `tf2-sensor-msgs` (one layer, 689 MB) and the removal of `ros-jazzy-launch-testing-ros`. `nav2dev_jazzy_build.sh` is that recipe; it was reconstructed afterwards and NOT used to build the image of these runs (rebuild with `TAG=nav2dev:jazzy-rebuild` to compare). apt line: `apt-get install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-opennav-docking ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-twist-mux ros-jazzy-vision-msgs ros-jazzy-tf2-sensor-msgs` |
| IA368II packages | `mission_up.sh` finds the pinned checkout through the git common dir (works from any worktree) |

## Round 1 (assisted, superseded)

First rehearsal on `origin/main` becc0a2 with the pocket-exit assist (turn into the kitchen, drive 1.1 m), a synthetic `StuckEvent`
injected after a teleop push, and the container copy of `myrobot_server.py` patched to drain 10x slower. Kept as history: stage 4 and
the battery rows are replaced by the autonomous ones above. Stage 7 (policy pass, `logs_run9_policy`, `logs_run10_policy_bad`): weights
loaded at boot in CHARGED, "sha256 522092edf12f"; a wrong sidecar was rejected; reload-only-in-CHARGED during CLEANING and the
scripted fallback were not observed live (unit tests cover them). Coverage there: ratio 0.528 in 600 s (battery 10x slower).

## Not covered

Lyrical, `dock_strategy:=ia368ii`, escape near the dock pocket, the policy pass in an autonomous mission, policy reload only in CHARGED
during a mission, the `cloud_sync` gate, the whole house (one room, virtual rectangle edges), SLAM, a COMPLETED coverage of the room
(a charge gives 50 simulation s of cleaning: 5 to 11 waypoints of 26).

## Reproduce

`tools/sim_bench/demo-sim.sh auto` (needs `.sim/myRobotLaserFixed.ttm` and `.sim/chargingBase.ttm`, local models; Docker; builds the
container on the first run, about 6 minutes). Then `demo-sim.sh verdict` prints the table again, `demo-sim.sh stop` stops the container
and the simulator it started. Individual steps: `up`, `stack`, `run`. The scene events alone: `OBSTACLE=0` skips the box.
