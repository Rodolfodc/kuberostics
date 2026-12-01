# Docking in CoppeliaSim: validation results (spec 012, 2026-11-30)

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

## Verdict

**In progress.** See the tables; the acceptance bar (6 of 6) is evaluated at the end.

## Pre-checks (passed, after the remap workaround)

One publisher each on `/myRobot/charging_base/strengthSignal` (`my_robot_charging_base_node`), `/myRobot/mux/docking`
(`docking_server`) and `/myRobot/cmd_vel` (`twist_mux`); docked strength 0.958 to 0.961; `dock_pose_estimator` telemetry
shows the beam; `docking_server` telemetry `missing_dependency` empty; `lock_stop` false; no other mux input active.

## Beacon strength (stepping, `dock_run_sim.py table`)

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

## Matrix 1: collision detection on (stock value)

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

## Single runs before the matrix

- Dock from (4.10, 3.95), inside the pre-staging tolerance: success, 29.6 / 5.2, end pose map (-0.008, 0.000, 0.004).
- Undock after it: success, 25.8 / 4.4, at most 5 mm off the pocket centre line, ending at map (-0.983, -0.002).
- Two earlier attempts without the tuning failed with 905 (TF extrapolation, stale detection).

## Defects found (not patched in `src/`)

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

## Procedure notes

- A second simulation start in one simulator session hung the Remote API (twice). Stop and start the simulator, or
  keep the simulation running and use `dock_run_restart.sh`.
- Odometry through the Remote API runs near 2 Hz and the scan near 5 Hz on this machine.
- Steps: `dock_run_up.sh`, `dock_run_remap_workaround.sh`, `dock_run_tune.sh`, then `SIM_HEADLESS=0 tools/sim.sh start`,
  `dock_run_sim.py load-robot`, `dock_scene_setup.py add` and `dock-robot`, `dock_run_sim.py start-paused`,
  `dock_run_stack.sh`, `resume`, `display off`, `dock_run_goal.py precheck`, `dock_run_matrix.sh`.
