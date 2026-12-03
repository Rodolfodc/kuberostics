# Mission rehearsal in the House scene (first full run)

Local-only measurements (Art. V), 2026-12-03, on `origin/main` becc0a2 (docking #89, escape policy #77 opt-in, Jazzy GIL fix #113,
solid walls #99; SLAM #95 not used: static map). Raw logs, CSVs and maps are gitignored (`.sim/mission-run/`, not committed).

## Setup and honest limits

| Item | Value |
|---|---|
| Distro | **Jazzy only** (`nav2dev:jazzy`); Lyrical not run |
| Simulator | CoppeliaSim 4.10.0, GUI mode with the display off, started by `tools/sim.sh`; House copy; `myRobotLaserFixed.ttm`; charging base at (4.10, 5.386), robot docked at (4.10, 5.216) |
| Real-time factor | 0.19 to 0.20 (host load 2.7 to 4, llama-server up, four other containers). Stepping not used: free-running |
| Container | `mission-jazzy`, `nav2dev:jazzy`, 4 CPUs, host network, ROS domain 93 (above 232 DDS refuses to start) |
| Stack | skeleton: `nav:=true with_sequencer:=true map_tf:=true real_nodes:=true with_ia368ii:=true wheel_bridge:=vacuum dock_strategy:=opennav beacon:=sim`, ground-truth odometry |
| `sim_slowdown` | **11** for every result below. 5 fails the undock (artifact, see defects) |
| Map | kitchen only (`dock_scene_map.py`, coverage rectangle x 0.8..4.38, y 2.0..5.0), re-expressed in the odometry-start frame (`mission_map_rotate.py`) and with the dock pocket opened by hand (`mission_map_open_pocket.py`); rectangle edges are virtual walls |
| Solid | `/house/walls` only. Doors, furniture, roof are not respondable: the robot drives through cupboards (the laser still sees them) |
| Battery | IA368II synthetic, drains per **wall** second (1 %/s in CLEANING): stock gives about 23 s of coverage per charge. Runs 5 to 10 scale the drain by 0.1 by patching the container copy of `myrobot_server.py` (env `BATTERY_DRAIN_SCALE`); third-party files in the repository untouched |
| Assists (bench, not product) | (a) `mission_exit_pocket.py`: after the undock, turn into the open kitchen and drive 1.1 m (defect D3); (b) `mission_inject_stuck.py`: a SYNTHETIC `StuckEvent` (a teleop push makes the coverage goal fail by skip ratio before the detector fires) |
| `nav2dev:jazzy` | not defined in the repo. It is `osrf/ros:jazzy-desktop-full` + one layer from a script no longer on disk (689 MB: `navigation2`, `nav2-bringup`, `opennav-docking`, `slam-toolbox`, `robot-localization`, `twist-mux`, `vision-msgs`, `tf2-sensor-msgs`) + removal of `ros-jazzy-launch-testing-ros` (rosdep puts it back, `mission_up.sh` build output shows it; remove it again). The ZMQ client is pip-installed at container start. No rebuild needed; rebuild recipe: `docker run osrf/ros:jazzy-desktop-full`, `apt-get install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-opennav-docking ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-twist-mux ros-jazzy-vision-msgs`, remove the package above, `docker commit` |

## Stage verdicts (run8 is the clean mission; run3, run4, run5 are the stock and failure evidence)

| # | Stage | Verdict | Numbers | Evidence (`.sim/mission-run/`) |
|---|---|---|---|---|
| 1 | Boot | PASS | sequencer core active 1.4 to 2.1 s, nav 2.1 to 2.8 s, ALL_ACTIVE; mode CHARGED/NONE, `docked` True; /map received; odom 3.7 to 4.4 Hz, scan 5.5 to 5.9 Hz wall (about 20 to 30 Hz sim) | `logs_run8`, `logs_run3` |
| 2 | Undock | PASS (sim_slowdown 11); FAIL at 5 | `UndockRobot` SUCCEEDED in 26 to 27 wall s (4.3 sim s) in every run at slowdown 11 (6 runs); `docked` cleared 0.4 to 0.7 s later | `logs_run8`, `logs_run1_slowdown5` |
| 3 | Coverage | PARTIAL, with the assist | run8: 2 `CoverRoom` goals (the second resumed at waypoint 0 after the escape), covered ratio **0.528** at the battery interrupt, 9 of 26 waypoints reached, 0 skipped; run5 (no interrupt): ratio 0.398, 8 of 26 skipped, `skip_ratio` failure at about 200 s. **Wall contacts 0** of 610 samples, closest wall 0.072 m (`checkDistance`, 0.5 s poll), min scan 0.176 m. Without the assist: 0 progress (D3) | `logs_run8`, `logs_run5_coverage_39pct`, `logs_run4_stock_cover_fail` |
| 4 | Stuck + escape (supervisor) | PASS with a SYNTHETIC event | `StuckEvent` NO_PROGRESS to supervisor: CANCELING coverage, `CLEANING/ESCAPING`, `Escape` goal, SUCCEEDED in 21 wall s (reverse 0.19 m, turn left, front clear 1.19 m), `CLEANING/COVERING` "escape succeeded", coverage goal resumed (`resumed=True`). The real `stuck_detector` was not exercised here: a teleop push toward a wall fails the coverage goal first (run7) and the pushed point of run5 was a virtual wall. The detector with a real wall contact is in DOCKING_SIM_VALIDATION.md | `logs_run8` (`inject.log`), `logs_run7_push_coverage_fail` |
| 5 | Return to dock | PASS (battery), 2 of 3 first-try | run8: `BATTERY_LOW_DOCK` at 0.50 during coverage, `DockRobot` SUCCEEDED first attempt, 83.8 wall s from the mid-kitchen; run4 38 s; run3 (stock) attempt 1 aborted, attempt 2 succeeded, 393 s (D2). No StuckEvent during any dock goal, no escape near the pocket | `logs_run8`, `logs_run3` |
| 6 | CHARGED | PASS | CHARGING flip, CHARGED 17.8 wall s after DOCKED (battery 0.71 to 1.0); `cloud_sync` gate not run (no cluster) | `logs_run8` |
| 7 | Policy pass | PARTIAL | `strategy:=policy` with `synthetic_policy.json` + sidecar: weights loaded at boot (mode CHARGED), "sha256 522092edf12f, run synthetic-test-pair"; the injected event found the front clear, so the policy phase ended at 0 steps, result strategy rl-path "front clear (0.75 m) after the policy phase". With a wrong sidecar: "policy weights rejected (sha256 mismatch)". Reload-only-in-CHARGED during CLEANING and the scripted fallback run were NOT observed live (unit tests cover them) | `logs_run9_policy`, `logs_run10_policy_bad` |

Mux (run8, to CHARGED): teleop 1232 messages (the assist), escape 208, docking 192; the Nav2 coverage commands go through an input the recorder does not list, so no per-input coverage count.

## Defects for ros-dev (no source changed here)

| # | Defect | Minimal reproduction | Log |
|---|---|---|---|
| D2 | Dock approach after Nav2 staging aborts with "Collision detected at pose (-0.50, 0.07)" when the robot arrives with a lateral error of a few centimetres in the 0.6 m pocket (real map, laser costmap), then the docking server spins in place (angular +-0.75) until `dock_approach_timeout` (330 s at slowdown 11) and "Timed out resetting dock approach"; the supervisor's second attempt succeeded. Intermittent: run4 and run8 docked first try | `demo-sim.sh up`, `stack`, `start`; battery interrupt (stock drain) right after the undock; or send `DockRobot` (`navigate_to_staging_pose` true) from a pose near staging with lateral error about 0.07 m | `logs_run3/skeleton.log` lines 508 to 520, `samples.csv` 83 to 430 s |
| D3 | After the undock the robot faces the dock, 1 m out; every first coverage waypoint fails (`RegulatedPurePursuitController detected collision ahead`, patience exceeded), then 8 waypoints are skipped in about 31 s and `CoverRoom` fails (`skip_ratio`, ratio 0.017); the supervisor then returns to the dock | same start, no assist | `logs_run4_stock_cover_fail/skeleton.log`, `timeline.csv` 70.9 s |
| A1 | sim_slowdown 5: undock `FAILED_TO_CONTROL` twice ("Lookup would require extrapolation into the future", `transform_tolerance` 0.1 x 5 = 0.5 s against TF gaps of 0.5 s or more at RTF 0.2). Configuration artifact, not a product bug: use slowdown >= 1/RTF with margin (11 works) | `SLOWDOWN=5.0 demo-sim.sh stack`, then `start` | `logs_run1_slowdown5` |
| D4 | One bring-up hang: `lifecycle_manager_core` stuck at "Configuring stop_guard" for 65 s, `CORE_START_FAILED`; stop_guard warned "failed to send response (timeout)" (a lost DDS service response; the sequencer did not resend). 1 of 9 starts | restart the stack repeatedly | `evidence_defects/D4_core_startup_hang_skeleton.log`, `logs_run6_core_startup_hang` |
| M1 | A map authored in the world frame with a non-identity static `map -> my_robot_odom` fails the dock staging goal ("Goal Coordinates of (-1.0, 0.0) was outside bounds"): the dock database is in the odometry-start frame and is handed to Nav2 as `map`. The map has to be in the odometry frame (robot docked at the origin, +x into the dock) | static transform at the docked pose + world-frame map | `logs_run2_world_frame_map` |

## Not covered

Lyrical, `dock_strategy:=ia368ii`, the real `stuck_detector` inside a supervisor mission, escape near the dock pocket (no StuckEvent during a dock goal occurred), policy reload only in CHARGED during a mission and the scripted fallback live, the `cloud_sync` gate, the whole house (one room, virtual rectangle edges), SLAM (not run: the extra route was skipped for time), a completed coverage of the room (battery stock window; with the 0.1 scale a 600 s coverage reached 0.528).

## Reproduce

`tools/sim_bench/demo-sim.sh up | stack | start | assist | stuck | dock | status | stop` (needs `.sim/myRobotLaserFixed.ttm` and `.sim/chargingBase.ttm`, local models). Stages that work live: 1, 2, 5, 6 and the escape with a synthetic event; coverage works only with the assist and for minutes; stage 7 and the stock-battery mission are better shown from the recorded logs.
