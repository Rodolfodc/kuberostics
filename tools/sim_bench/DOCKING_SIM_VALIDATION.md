# Docking in CoppeliaSim: validation results (spec 012)

## Re-validation after the fixes (2026-12-01)

Code: `feat/dock` aa1848a, stock configuration (no container patch; collision detection on), Jazzy (`nav2dev:jazzy`),
CoppeliaSim 4.10.0 GUI mode with the display off, same House copy, dock and robot as below. Local-only (Art. V). Machine:
32 threads, load 1.3 to 2.0, llama-server up (Qwen3.5-9B), one unrelated container running. Real-time factor 0.17 to
0.20. `sim_slowdown` 11, free map, ground-truth odometry. Read back in the running nodes: `transform_tolerance` 1.1,
`external_detection_timeout` 11, `signal_timeout_s` 6.6, `dock_feedback_stale_s` 110, `undock_timeout_s` 660,
`use_collision_detection` true, `dock_collision_threshold` 0.4, `k_delta` 3.0, plugin `SimpleNonChargingDock`.

**Verdict:** the isolated matrix passes; the supervisor cycle reaches CHARGED 2/2, but its closing undock was never
completed on stock limits (cancelled by `stop` once, cut by the injected limit once); undock from a docked start passed 2
of 3. Defects 3 and 7 remain in part.

| Scenario | Result |
|---|---|
| Matrix, isolated goals, poses A, B, C x 2 (undock limit 60 s) | dock 6/6, 0 retries; undock 6/6; 0 collision aborts; 0 StuckEvent; no replayed pose overlaps `/house` (27 to 88 per trace) |
| Supervisor cycle (undock, cover, battery 0.50, dock, CHARGING, CHARGED) | 2/2; DockRobot succeeds first attempt |
| CHARGING flip, sensor distance to the dock point | 0.32 and 0.40 m (cycles), 0.40 m (injected-failure return) |
| Undock from the docked pose, never-docked server | accepted 3/3, succeeded 2/3 |

Matrix: dock 58 to 87 wall s (10.7 to 15.3 sim s), end lateral offset at most 1 mm, end yaw at most 0.007 rad, sensor distance
0.08 to 0.10 m, first strength above 0.8 at 0.39 to 0.40 m. Undock 26 wall s, ends 1.05 to 1.07 m out, yaw at most
0.11 rad (B2). Dock-phase poses of the first cycle and of the injected-failure session also show no overlap.

The one failed undock (first goal of the session) was FAILED_TO_CONTROL after 0.48 m: no new `base_link` to
`my_robot_odom` transform for 1.1 s (= `transform_tolerance`). Not seen again; odometry runs at 2.4 Hz here (largest
gap 0.7 s in a later 40 s sample). The following dock from -0.51 m succeeded.

Injected undock failure (test only: `undock_timeout_s` set to 9 at runtime): exactly 2 goals, `UNDOCK_FAILED`, no third
goal while CLEANING was republished; then `stop` sent DockRobot with `navigate_to_staging_pose` false from 0.81 m,
which succeeded.

### The eight defects

| # | Status |
|---|---|
| 1 beacon not sunk | fixed: one publisher on each checked topic |
| 2 undock refused from a docked start | fixed |
| 3 beacon bridge race | **partly: see below**. No torn-reading log; rate 2.2 to 3.5 Hz of 10 |
| 4 timeouts not scaled | fixed (values read back; undock goal accepted with the long limit) |
| 5 watchdog kills slow undock | not seen again (26 s undocks; the scaled 110 s bound alone would also pass them) |
| 6 unbounded undock retries | fixed (injected failure) |
| 7 stranded after an interrupted undock | **remains in a variant (below)**; failed undock then `stop` returns to the dock; battery interrupt during an undock not exercised |
| 8 final heading, blind undock, pocket collisions | fixed in effect: yaw at most 0.007 rad, no abort, no overlap; the undock is still blind |

### Open, for ros-dev

- **TF gap abort.** 1 of 9 undocks left at the stock limit (first goal of the session) ended FAILED_TO_CONTROL, see above.
- **False "no beam" readings (defect 3).** `vacuum_sim_bridge/beacon_core.py` `_read` (lines 45 to 48) returns
  `(0.0, 0.0)` on one missing strength signal. Probably (not verified) the bridge clears the signal and polls again
  before the scene script has run. Measured: a docked, static robot published 74 of 215 strengths as 0.0 (34 %). In the matrix undocks 389 of 973 were
  0.0, against 21 to 25 % on the old code. The static detected pose alternated by 5 mm. Docking still succeeded.
  Suggestion: report no beam only after several misses or a time bound.
- **Stop within a few seconds of start strands the robot.** `vacuum_supervisor/dock_rows.py` line 91
  (`('DOCKING', 'undock')`) and `_after_cancel` (line 121). With the robot still near the base and the battery full,
  `behaviour_server` goes AUTODOCKING, CHARGING, CHARGED within about 2 s; the supervisor saw CHARGING, cancelled the
  undock, and `_after_cancel` sends no dock goal for CHARGING or CHARGED. The robot stayed 0.19 m out (sensor 0.27 m),
  submode NONE, mode CHARGED. Seen once.

Not run: dock from the docked pose, `dock_strategy:=ia368ii`, Lyrical, a map with the house walls, Nav2 inflation at the pocket.

Steps: `dock_run_up.sh`; `SIM_HEADLESS=0 tools/sim.sh start`; `dock_run_sim.py load-robot`; `dock_scene_setup.py add`
and `dock-robot`; `dock_run_sim.py start-paused`; `dock_run_stack.sh`; `resume`; `display off`; `dock_run_goal.py
precheck`; `UNDOCK_LIMIT=60 dock_run_matrix.sh`. For the cycle: `dock_run_restart.sh`, `dock_run_goal.py watch`, then
`start_stop`.

## First validation, old code (2026-11-30, `feat/dock` 78f34e2)

The container-only helpers it names (`dock_run_remap_workaround.sh`, `dock_run_tune.sh`) are removed.

Code under test: `feat/dock` 78f34e2, Jazzy (`nav2dev:jazzy`, opennav_docking 1.3.14), CoppeliaSim 4.10.0 GUI mode with
the display disabled during the runs, House scene working copy with the course dock at world (4.100, 5.386) and
`myRobotLaserFixed.ttm` docked at (4.100, 5.216). Local-only (Art. V). Raw logs: ignored `.sim/dockrun/`.

Machine: 32 threads, load average 2 to 3.5, no llama-server, no other container during the runs. Real-time factor of the
simulator 0.17 to 0.20 (0.048 with the display on). `sim_slowdown` 11. Free map; isolated action goals, the supervisor
not commanding (behaviour mode CHARGED).

**Not a stock run.** Two things were changed in the container only (repository `src/` untouched):

1. `dock_run_remap_workaround.sh`: without it the beacon topics have two publishers (defect 1).
2. `dock_run_tune.sh` and `dock_run_restart.sh`: `controller.transform_tolerance` 0.1 to 1.5 s,
   `external_detection_timeout` 1.0 to 5.0 s, `dock_pose_estimator.signal_timeout_s` 0.6 to 3.0 s.

### Verdict

**Not validated.** Not met on the stock code; not met with the container-only changes either: with collision detection on
4 of 6 dockings succeed; with it off 6 of 6 dock and 6 of 6 undocks report success, but 2 of those undocks put the robot
body through the house geometry. The supervisor-driven cycle fails at the undock.

### Pre-checks (passed, after the remap workaround)

One publisher each on `/myRobot/charging_base/strengthSignal` (`my_robot_charging_base_node`), `/myRobot/mux/docking`
(`docking_server`) and `/myRobot/cmd_vel` (`twist_mux`); docked strength 0.958 to 0.961; `dock_pose_estimator` telemetry
shows the beam; `docking_server` telemetry `missing_dependency` empty; `lock_stop` false; no other mux input active.

### Beacon strength (stepping, `dock_run_sim.py table`)

Distance from the beam origin to the docking sensor front face; robot facing the dock.

| d (m) | off axis (deg) | strength | relative angle (rad) |
|---|---|---|---|
| 0.20 / 0.50 / 1.00 / 1.50 / 2.00 | 0 | 0.902 / 0.752 / 0.502 / 0.252 / 0.002 | 0.000 |
| 0.50, 1.00, 1.50 | 5 | 1 - d/2 + 0.002 | 0.087 |
| 0.50, 1.00, 1.50 | 10 | 1 - d/2 + 0.002 | 0.174 |
| 1.00 | 15 | 0.502 | 0.262 |
| 1.00 | 20, 30 | no signal | no signal |
| 2.20 | 0 | no signal | no signal |
| 1.00 | 0, robot turned +10 / -10 deg | 0.502 | -0.175 / +0.174 |

The visible wedge is 15 to 20 deg half angle (relaxed robot rule, 28 cm Kinect), not the 7 deg of the profile.

### Matrix 1: collision detection on (stock value)

Start poses (world x, y, heading): A (3.20, 4.20, 0), B (3.00, 4.45, 180), C (3.35, 4.30, -90). Times are wall s / sim s.
"0.8 at" is the sensor distance where the strength first exceeds 0.8, the `near_base` rule of `behaviour_server`.

| Run | Dock result | retries | total | to staging | perception | controlling | final strength | sensor d (m) | 0.8 at (m) | Undock (30 s limit) |
|---|---|---|---|---|---|---|---|---|---|---|
| A1 | success | 1 | 72.2 / 13.2 | 32.4 / 6.4 | 8.8 / 1.5 | 31.0 / 5.4 | 0.949 | 0.107 | 0.376 | success, 25.7 / 4.4 |
| B1 | FAILED_TO_CONTROL 905 | 2 | 67.3 / 11.8 | 60.2 / 10.6 | 4.0 / 0.7 | 3.1 / 0.6 | 0.458 | 1.089 | none | not docked |
| C1 | FAILED_TO_CONTROL 905 | 2 | 58.7 / 10.7 | 35.9 / 6.8 | 8.3 / 1.4 | 14.5 / 2.5 | 0.582 | 0.840 | none | not docked |
| A2 | success | 0 | 59.9 / 10.9 | 31.5 / 6.1 | 0 | 28.4 / 4.8 | 0.952 | 0.102 | 0.391 | success, 26.2 / 4.5 |
| B2 | success | 1 | 89.5 / 15.8 | 57.8 / 10.4 | 3.3 / 0.6 | 28.4 / 4.9 | 0.0 (dropout) | 0.088 | 0.405 | success, 26.0 / 4.6 |
| C2 | success | 0 | 67.4 / 12.1 | 37.8 / 7.1 | 0 | 29.6 / 5.1 | 0.952 | 0.101 | 0.387 | FAILED_TO_CONTROL 905 |

Dock 4 of 6, undock 3 of 4. StuckEvent count 0 in every goal; `/myRobot/mux/docking` publisher count 1 in every dock.
Every failure is the controller's "Collision detected" inside the pocket (local costmap), none is a real contact.

### Matrix 2: `controller.use_collision_detection` false (everything else equal)

| Run | Dock total (wall / sim s) | to staging | controlling | end pose map (x, y, yaw rad) | strength | sensor d (m) | 0.8 at (m) | Undock | body overlaps /house |
|---|---|---|---|---|---|---|---|---|---|
| A1 | 58.7 / 10.9 | 30.2 / 6.0 | 28.5 / 4.9 | -0.027, -0.001, 0.048 | 0.949 | 0.107 | 0.384 | success 26.0 / 4.5 | no |
| B1 | 87.0 / 15.4 | 57.0 / 10.3 | 30.0 / 5.1 | -0.024, -0.007, 0.105 | 0.950 | 0.105 | 0.396 | success 25.9 / 4.4 | no |
| C1 | 64.6 / 11.7 | 36.8 / 6.9 | 27.8 / 4.8 | -0.011, -0.021, 0.109 | 0.956 | 0.092 | 0.399 | success 25.7 / 4.3 | no |
| A2 | 71.9 / 13.1 | 33.2 / 6.5 | 38.7 / 6.6 | -0.024, -0.011, **0.394** | 0.946 | 0.114 | 0.392 | success 26.0 / 4.6 | **yes, undock, 15 of 27 poses** |
| B2 | 89.6 / 15.7 | 58.5 / 10.4 | 31.1 / 5.3 | -0.020, 0.001, 0.027 | 0.952 | 0.100 | 0.389 | success 25.9 / 4.4 | no |
| C2 | 74.8 / 13.4 | 36.4 / 6.8 | 38.4 / 6.6 | -0.020, -0.011, **0.255** | 0.951 | 0.103 | 0.387 | success 26.1 / 4.5 | **yes, undock, 9 of 29 poses** |

All docks: success, error 0, 0 retries, 0 StuckEvent, 1 publisher on `mux/docking`. Success is judged by distance only,
so a dock can end 23 deg off; the blind reverse then drifts sideways (A2 ends 0.38 m off the axis). Overlap is a static
replay of the 1 Hz poses (`dock_run_replay_check.py`): the House shapes do not stop the robot. The matrix 1 successful
docks and undocks show no overlap.

### Supervisor-driven cycle (collision detection off)

- Dock with an isolated goal, then `start_stop start`: the supervisor enters DOCKING (undock) and cancels the goal after
  10 s (`FEEDBACK_STALE`). Retries are then refused ("not in the dock") without end: 14 undock goals, 14 failures, no
  `UNDOCK_FAILED`, until the battery rule (0.50) requested AUTODOCKING. The supervisor kept `docked` true, sent no dock
  goal, and left the robot 0.57 m from the dock.
- A second attempt (lifecycle cycle of the supervisor with `dock_feedback_stale_s` 110 and `start_docked` false at
  runtime, robot teleported 1.35 m away) sent no dock goal either in the 40 s observed (mode AUTODOCKING, submode NONE);
  probably `docked` was not re-read at configure (not verified). Stopped there.
- So the **distance at the real CHARGING flip was not measured**. Proxy: strength first above 0.8 at 0.38 to 0.41 m.

### Single runs before the matrix

- Dock from (4.10, 3.95), inside the pre-staging tolerance: success, 29.6 / 5.2, end pose map (-0.008, 0.000, 0.004).
- Undock after it: success, 25.8 / 4.4, at most 5 mm off the pocket centre line, ending at map (-0.983, -0.002).
- Two earlier attempts without the tuning failed with 905 (TF extrapolation, stale detection).

### Defects found (not patched in `src/`)

1. **Beacon not sunk (blocker, ros-dev).** `vacuum_bringup/dock_wiring.py` `ia368ii_remaps` keys the remaps `'myrobot'`;
   `skeleton.launch.py` `ia368ii_nodes` looks them up by executable, `'myrobot_server'`. The process runs with no `-r`
   for the beacon topics and publishes its random strength next to the real beacon. `test_dock_wiring.py` checks the
   dict, not the launched node.
2. **Undock from a docked start fails (blocker for D-43, ros-dev/architect).** A `docking_server` that has not docked
   since start answers an undock with "Robot is not in the dock, no need to undock" and aborts (result error_code 0).
3. **Beacon bridge race (ros-dev).** `BeaconBridge` reads and clears the two signals in separate calls, each waiting a
   simulation step: it publishes a valid strength with angle 0.0. At 1.35 m with 0.1 rad heading error the detected
   dock pose jumps 13 cm sideways. The node also runs near 1.7 Hz here, not `dock.rate_hz` 10.
4. **Timeouts not scaled by `sim_slowdown` (ros-dev):** the three values in the tuning above. The supervisor also sends
   `UndockRobot.Goal()` with the default 30 s wall limit; a measured undock takes 26 s at real-time factor 0.18.
5. **Supervisor watchdog kills every slow undock (ros-dev).** `UndockRobot` has no feedback, yet
   `dock_goals.py` applies `dock_feedback_stale_s` (10 s, not in `DOCK_WALL_CLOCK_PARAMS`) to it.
6. **Undock retries are unbounded (blocker, ros-dev).** `dock_rows.py` `DockRows.on_mode` sets `attempts` to 0 for any
   mode outside the dock modes when the kind is `undock`; behaviour publishes CLEANING at 5 Hz.
7. **Robot stranded after an interrupted undock (ros-dev).** The battery path leaves DOCKING without clearing `docked`,
   so `send_dock_goal` returns nothing in AUTODOCKING.
8. **Final heading is not controlled and undock is blind (Q-43, ros-dev/architect).** See matrix 2; collision detection
   on gives false or early aborts in the 0.59 m pocket (3 of 10 goals in matrix 1), off lets the robot cut the partition.

### Remaining to validate (after the fixes)

- Stock run with no container patch; rerun the 6 dockings and undocks with collision detection on.
- Full supervisor cycle: start (undock), cover, stop, dock, CHARGING flip distance, CHARGED, undock again.
- Dock from the docked start pose, and Nav2 inflation at the pocket (not exercised: free map, starts in the open).
- T1218(a) `dock_strategy:=ia368ii beacon:=sim`: not run. Lyrical: not run in the simulator.
- A map with the house walls instead of the free map.

### Procedure notes

- A second simulation start in one simulator session hung the Remote API (twice). Stop and start the simulator, or
  keep the simulation running and use `dock_run_restart.sh`.
- Odometry through the Remote API runs near 2 Hz and the scan near 5 Hz on this machine.
- Matrix 2 replaces collision detection with `COLLISION=false dock_run_tune.sh`.
- Steps: `dock_run_up.sh`, `dock_run_remap_workaround.sh`, `dock_run_tune.sh`, then `SIM_HEADLESS=0 tools/sim.sh start`,
  `dock_run_sim.py load-robot`, `dock_scene_setup.py add` and `dock-robot`, `dock_run_sim.py start-paused`,
  `dock_run_stack.sh`, `resume`, `display off`, `dock_run_goal.py precheck`, `dock_run_matrix.sh`.
