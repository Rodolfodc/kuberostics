# Battery low threshold 50 %: run on the integrated stack

Local-only measurements (Art. V), CoppeliaSim 4.10.0, display ON (GUI), House scene copy with the dock at base (4.100, 5.386) yaw -180 and the combined model
`myRobotLaserFixed.ttm` docked at (4.100, 5.216) yaw 0 (that run used the earlier Kinect-hidden workaround; since then the dock script itself accepts any robot object, see DOCK_SCENE_FACTS.md). Stack: `full_live_up.sh`
container (jazzy), vacuum sim bridges, Nav2, real coverage/escape/stuck nodes, supervisor with dock-when-idle, sequencer; the IA368II nodes started by
`battery50_launch.sh`. Map from `dock_scene_map.py` (kitchen box, coverage rectangle x 0.8..4.38, y 2.0..5.35, 8.8 m2 free). Raw logs stay in the ignored `.sim/run50/`.

## Where the threshold is

`behaviour_server.py` of IA368II: module constant `BATTERY_LOW = 0.25` (line 24), compared in `_tick` with `msg.percentage` as a 0..1 fraction. It is hard-coded: no
parameter, no launch argument. The skeleton launch starts the stock executable, so it cannot be changed from our launch files.
Used for this run: `battery50_launch.sh` starts the stock `behaviour_server` through a wrapper that sets `BATTERY_LOW = 0.5` on the imported module before
calling its `main()` (third-party files untouched). That is a runtime patch of a third-party module, not subclassing; the project rules forbid subclassing or
replacing `BehaviourManager`, so it needs an owner/architect decision before it is used outside experiments.
Least invasive alternative inside Art. II: our supervisor watches `/myRobot/battery_state` and requests docking itself with `start_stop "stop"` at its own threshold
(the same mechanism as dock-when-idle); the stock 0.25 rule then stays only as a fallback.

## The battery is synthetic and runs on WALL time

`myrobot_server` (IA368II) fabricates the battery: -0.002 per 0.2 s timer tick while CLEANING (1 % per wall second), +0.004 per tick while CHARGING (2 % per wall second),
no link to the simulator. With the display on the simulator ran at 0.04 to 0.05 of real time with the whole stack, so 50 wall seconds of cleaning (100 % to 50 %) are only
2 to 3 simulated seconds: at most about 1 m of driving. The charging base signal is synthetic too: `near_base` is `random() > 0.7` per tick while in AUTODOCKING/CHARGING/CHARGED,
so CHARGING starts 0.2 to 4 s after AUTODOCKING wherever the robot is. Nothing in the stock autodocking drives the robot to the dock.

## Run 1: robot docked at (4.10, 5.216) (the owner's start)

`start` at wall 58.8 s: CLEANING; coverage goal accepted; the planner failed at wall 22 s later: `failed to plan from (4.14, 5.23) to (1.08, 2.28)` (Nav2
`robot_radius` 0.18, inflation 0.35: the docked robot centre is 0.17 to 0.19 m from the wall face, inside the inscribed zone, and the charging condition needs the
docking sensor within 0.1 m of the beam origin, i.e. centre <= 0.19 m from the dock origin). Coverage failed, the supervisor sent `stop` (dock-when-idle): AUTODOCKING at battery 78 %
(NOT the 50 % rule), CHARGING 4 s later at 77 %, CHARGED at 99 % (stop latched). The robot moved 0.28 m in total (the stock docking node published 7 blind commands
and the robot crept 0.1 m, from (4.099, 5.199) to (4.147, 5.218) before AUTODOCKING and (4.134, 5.237) during CHARGING), staying 0.15 to 0.19 m from the dock origin. The battery never reached 50 %.

## Run 2: robot teleported to (4.10, 4.95) yaw 180 (0.44 m from the dock, facing out), `start`

Wall seconds on the monitor clock (`sim` = simulated seconds); pose and distance to the dock origin (4.10, 5.386), ground truth:

| event | wall s | sim s | pose | dist to dock | battery |
|---|---|---|---|---|---|
| CLEANING (start) | 8.2 | 0.4 | (4.100, 4.951) | 0.44 m | 100 % |
| AUTODOCKING #1 (battery 50 %) | 58.9 | 2.9 | (4.001, 4.390) | 1.00 m | 51 % |
| CHARGING #1 | 63.1 | 3.0 | (3.984, 4.352) | 1.04 m | 53 % |
| CLEANING #2 (battery full) | 85.0 | 3.5 | (3.984, 4.353) | 1.04 m | 99 % |
| AUTODOCKING #2 (`BATTERY_CROSSED_50`) | 134.6 | 3.9 | (3.954, 4.296) | 1.10 m | 50 % |
| CHARGING #2 | 136.5 | 4.0 | (3.942, 4.274) | 1.12 m | 50 % |
| CLEANING #3 | 160.6 | 5.1 | (3.928, 4.242) | 1.16 m | 95 % |
| AUTODOCKING #3 | 210.0 | 7.4 | (3.588, 3.795) | 1.67 m | 50 % |
| CHARGING #3 | 212.2 | 7.5 | (3.580, 3.785) | 1.68 m | 50 % |
| CLEANING #4 | 235.4 | 8.6 | (3.570, 3.773) | 1.70 m | 92 % |

* Chain seen: CLEANING -> AUTODOCKING -> CHARGING -> CLEANING (a full battery returns to CLEANING; CHARGED only follows a latched `stop`, as in run 1).
  Submode: CLEANING/COVERING, then AUTODOCKING/NONE and CHARGING/NONE.
* AUTODOCKING and CHARGING started 1.0 to 1.7 m from the dock and the robot stayed there (idle, `cmd_vel` none) during CHARGING: nothing drives it to the dock. The
  stock `autodocking_server` did publish blind commands on `/myRobot/mux/docking` (8 activations, e.g. linear 0.20 to 0.30, angular -0.33 to 0.21) but the robot did not move.
* Coverage progress: ratio 0.013 at start, 0.045 at the first AUTODOCKING, 0.095 at the third, 0.121 at the end; every AUTODOCKING cancels the goal (CANCELED) and
  CLEANING sends a new one (resumed 3 times, 5 goals, 1 failed, 3 cancelled, 0 succeeded). Whole log: 10.5 simulated seconds, 1.82 m of path, farthest point 2.16 m from the dock.
* Counters at the end: stuck events 0, escapes 0, stop lock never set, dock requests 1, dock resends 0, watchdog losses 0, notifications: one `COVERAGE_FAILED` (run 1 only).

## Things that did not work or need care

* Starting the bridges while the simulation runs hung the simulator Remote API twice (12 stale connections, calls unanswered; at one step per second every request waits a step);
  it recovered once the clients were gone, and once the simulator had to be restarted with the wrapper and the scene rebuilt with `dock_scene_setup.py` (dock and robot are rebuilt the same way).
  The stack came up cleanly only with the simulation PAUSED, then resumed.
* The simulation paused itself at t = 0.15 s after every start (the House scene or model scripts) and once more at t = 183.1 s during run 2 (unexplained); resumed with `startSimulation`.
* The first launch used `sim_slowdown` 11 and 22 from earlier measurements; the run used 25 (measured 0.04 to 0.05).
* The robot was teleported for run 2 (the ground-truth odometry is relative to the start pose, so the map frame stays consistent); stopping the simulation afterwards restored the docked start pose (4.100, 5.216).
* With the display on, a battery that drains per wall second makes any in-simulator "full cycle" nearly static; a real test needs the battery tied to simulation time (the course scene has such a
  battery script, 1 % per simulated second) or the supervisor-side threshold above.

## Local-only helpers added

`battery50_launch.sh` (container side), `dock_live_monitor.py` (events, battery, pose, coverage, notifications, telemetry), `dock_live_ctl.py` (`start`/`stop` service), `dock_scene_map.py` (Nav2 map from collision probes).
Pictures in `.sim/shots/` (not committed): `battery50_trajectory_kitchen.png`, `battery50_trajectory_house.png`, `battery50_battery_vs_time.png`.
