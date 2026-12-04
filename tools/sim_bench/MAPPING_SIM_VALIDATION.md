# Whole-house autonomous mapping in the House scene

Local-only measurements (Art. V), 2026-12-03, Jazzy only. Evidence is **local and not committed**, in
`/home/rodolfo/Documents/projeto_final_ia386ii/mission-run/` (`logs_<run>/`, `maps_<run>/`; the worktree folder `.sim/mission-run` is a
symlink to it). Command: `tools/sim_bench/demo-map.sh auto` (needs `.sim/myRobotLaserFixed.ttm`, `.sim/chargingBase.ttm`, Docker; see the
header of the script). The runs below used PR #123 (mission runner) and PR #124 (pocket exit, with the `sim_slowdown` scaling of
`pocket_exit_timeout_s`) merged locally; nothing under `src/` was edited.

## What is autonomous, and what is not

| Item | Autonomous? | Notes |
|---|---|---|
| `start` | operator button | the only command after the stack is up (the `StartStop` service of IA368II, as on the real robot) |
| Undock, pocket exit, exploration, goals | yes | supervisor `EXPLORING` -> `Explore` action -> `exploration_server` -> `NavigateToPose` -> Nav2 |
| Map | yes | `slam_toolbox` started with the robot docked at the origin (the map frame IS the odometry-start frame, M1), loop closing OFF as shipped; no hand-edited map |
| Teleop, injected events | none | the report counts the messages that reach the `teleop` mux input: 0 |
| Environment actions (Remote API) | yes, scene only | walls made respondable at run time (`solid_walls.py`); furniture, doors and the roof are left exactly as in the scene |
| Bench settings (not product behaviour) | see below | `parameter explore_on_start`, exploration timeouts, battery clock scale, `battery_dock_threshold` 0.0 |

Bench settings, all through public interfaces (launch `SetParametersFromFile`, ROS parameters, `/clock`):

| Setting | Why |
|---|---|
| `explore_on_start: true` on `/supervisor` (`map_skeleton.launch.py`) | `skeleton.launch.py` does not expose it and the supervisor reads it at construction. `exploration_server` is also not in any launch: `map_stack.sh` starts it and does configure + activate |
| `frontier_timeout_s` 900, `explore_timeout_s` 100000 on `exploration_server` | wall seconds in the node, not scaled by `sim_slowdown` (default 60 s is 10 simulation seconds at RTF 0.17: shorter than one frontier trip) |
| `battery_dock_threshold: 0.0` | the supervisor's own battery rule sends the IA368II `stop` command, which ends in CHARGED and never resumes (defect E2). With 0.0 only the IA368II rule (battery <= 0.25: AUTODOCKING, CHARGING, then CLEANING by itself, `behaviour_server.py` lines 167 to 173) is left |
| `/clock` = simulation time / 3 for `/myrobot` only (`BATTERY_CLOCK_SCALE`) | the battery drains per tick of that node's clock; at k = 1 one charge is about 75 simulation s of driving (about 5 m of Nav2 travel after the pocket exit); k = 3 gives about 225 simulation s. Charging is 3x slower as well |
| `sim_slowdown` 11 | RTF about 0.17 on this machine |

## Result of the first runs

Machine state: CoppeliaSim 4.10.0 with the GUI mode and the display off, House copy, `myRobotLaserFixed.ttm`, real-time factor about
0.17 (436 simulation s in 2557 wall s), `sim_slowdown` 11, container `mission-map` (`nav2dev:jazzy`, 4 CPUs, domain 95), host load from
llama-server, k3d and another agent's apt activity. 32 cores, 30 GB.

| Stage | Autonomous? | `logs_map1` (older stack; a manual `DockRobot` goal was sent late for a diagnosis, see below) | `logs_map2` (`demo-map.sh auto`, PR 124 update, fully unattended, stopped at 276 simulation s) |
|---|---|---|---|
| Boot, `ALL_ACTIVE` | yes | PASS (3 stack attempts with a wrapper that set the parameters globally, B1) | PASS, first attempt |
| Undock | yes | PASS (27.4 s) | PASS (26.9 s) |
| Pocket exit | yes | FAIL (30 s timeout of the old launch; the robot went on with the cleaning rows) | FAIL: timeout is now 330 s (`Escape goal accepted ... timeout 330.0 s`, no override) but the escape ended after 7.1 s with `odometry lost` (E4); no `pocket exit succeeded` |
| Exploration (frontier goals through Nav2) | yes | 23 Nav2 goals, 15 SUCCEEDED, 7 ABORTED; 6 frontiers blacklisted | 26 goals, 12 SUCCEEDED, 14 ABORTED; 8 frontiers blacklisted, 27 `collision ahead` |
| Low battery, dock (IA368II rule, threshold 0.0) | yes | AUTODOCKING at 0.25 (227 simulation s), DockRobot sent, FAILED twice (E3: collision, FAILED_TO_CONTROL) | AUTODOCKING at 0.25 (227 s), FAILED twice (E3: FAILED_TO_STAGE with the collision check off, 252 s) |
| CHARGING, resume of the exploration | not reached | not reached: no battery cycle completed in either run | not reached |
| Map saved with `map_saver` | yes | `maps_map1/house.pgm` (436 simulation s) | `maps_map2/house.pgm` (276 simulation s) |
| Teleop messages on the mux | none | 0 | 0 |

Map and floor plan (approximate truth, see the last section):

| Metric | map1 | map2 |
|---|---|---|
| Wall s / simulation s | 2557 / 436 | 1550 / 276 |
| Path length (ground truth, 1 Hz) | 71.0 m | 57.6 m |
| Map free area (cells) | 70.6 m2 | 77.2 m2 |
| Floor plan free area / reachable (approximate) | 85.5 / 59.1 m2 | 85.5 / 59.1 m2 |
| Mapped part of the free floor plan / of the reachable part | 67 % / 62 % | 67 % / 62 % |
| Wall cells of the plan with a map wall within 0.10 m | 77 % | 81 % |
| Frame residual of `map -> base_link` against ground truth (loop closing off) | mean 0.07, max 0.27 m | mean 0.23, p95 0.61, max 0.66 m |
| Rooms: mapped share of the reachable cells | kitchen 100, living 90, dining 100, corridor 100, bedroom 86, bathroom 83, toilet 90, backyard 93, entrance 46, entrance ramp 14 | kitchen 99, living 94, dining 97, corridor 96, bedroom 99, bathroom 93, toilet 90, backyard 94, entrance 46, entrance ramp 12 |
| `collision ahead` / new paths | 8 / 1867 | 27 / 1377 |
| Stuck events, replans through recovery behaviours | 0, 0 (no `Running ...` recovery line in the log) | 0, 0 |
| Battery cycles completed | 0 (1 dock attempt, failed) | 0 (1 dock attempt, failed) |
| Loop closures | off | off |

Maps with the trajectory (local): `mission-run/map_final_map1.png`, `mission-run/map_final_map2.png`; the dock crop of map2 is
`mission-run/dock_crop_map2.png`. All ten rooms of the House were entered by the trajectory in map1 (the open doors let the robot and
the laser through); the entrance and the entrance ramp are mostly outdoors in the approximate plan, which is why their share is low.
The whole house was **not** mapped autonomously end to end: the exploration did not finish (neither run reached `explore succeeded`),
and the robot could not return to the dock after the battery ran down, so no recharge and no resumption was observed.

Why the dock fails (E3, root cause): without loop closing the `map -> odom` correction drifts (up to 0.66 m in map2) and the SLAM
map shows ghost walls through the pocket; the dock and its staging pose (-1.0, 0.0) are fixed in the map frame, so the global planner
finds no path to the staging pose ("Failed to create plan with tolerance of 0.3", `FAILED_TO_STAGE`). With the stock collision check
the approach from a reachable staging pose aborts with "Collision detected" (`FAILED_TO_CONTROL`). `DOCK_COLLISION_CHECK=0` only moved
the failure to the first of the two.

## Findings and defects

| # | Finding | Evidence | Smallest fix |
|---|---|---|---|
| E1 | The skeleton cannot explore: `explore_on_start` is not a launch argument, `exploration_server` is in no launch and not in `lifecycle_core.yaml`, and its `frontier_timeout_s` and `explore_timeout_s` are not scaled by `sim_slowdown` | `supervisor_node.py:73`, `exploration.launch.py` header, `map_stack.sh` | ros-dev: launch argument `explore:=true` that sets the supervisor parameter, adds `exploration_server` to the core list (003-R26) and scales its timeouts |
| E2 | After a battery-initiated dock (supervisor rule at 0.5) the robot ends in CHARGED and does not resume | comment at `supervisor_node.py:65`, `behaviour_server.py:152 to 173` (a `stop` sets `stop_requested`), `logs_d3fix6` of the mission round | ros-dev: send `start` once CHARGED when the dock was battery-initiated (`_dock_by_battery` exists), or let the IA368II rule do it (threshold 0) |
| E3 | Docking on a SLAM map fails in both runs: `FAILED_TO_CONTROL` ("Collision detected at pose (-0.81, -0.58)", map1) and, with `DOCK_COLLISION_CHECK=0`, `FAILED_TO_STAGE` (planner cannot reach the staging pose (-1, 0), map2). Cause: drift of `map -> odom` without loop closing plus ghost walls at the pocket; the dock pose is fixed in the map frame | `logs_map1/skeleton.log`, `logs_map2/skeleton.log` (`Navigation request to staging pose failed`), `timeline.csv` (`DOCK_FAILED error 905/903`), `mission-run/dock_crop_map2.png` | ros-dev: use the beacon detection (`detected_dock_pose`) for the staging pose instead of the fixed map pose, or re-anchor the dock pose after a loop-closing/relocalisation; as a minimum, dock before the drift grows |
| E4 | With the PR 124 update the pocket exit timeout is 330 s as intended, but the exit still FAILS after 7.1 s: `escape: session end: failure: odometry lost` (SLAM stack starting, costmap resizing) | `logs_map2/skeleton.log` lines 399 to 419 | ros-dev: look at the odometry-staleness limit of `escape_server` under `sim_slowdown` and load |
| E5 | 6 of 23 frontier goals were blacklisted because Nav2 cannot plan into unknown cells (`allow_unknown: false`): "Failed to create plan with tolerance of 0.3" | `logs_map1/exploration_server.log`, `planner_server` warnings | expected with this planner configuration; the frontier target should be a known free cell near the frontier |
| E6 | SLAM without loop closing draws ghost walls in the middle of the map after revisits (see the PNG); frame residual against ground truth: mean 0.07 m, max 0.27 m | `logs_map1/map_final.png`, `metrics.json` | loop closing diverges in this scene (PR 103 round 4) |
| B1 | Bench: a global `SetParameter` in the wrapper launch made `lifecycle_manager_core` bring-up fail 3 of 3 times (stop_guard got a second configure); `SetParametersFromFile` keyed on `/supervisor` works | `logs_map1/skeleton_failed_*.log` | none, bench note |
| B2 | Bench: `getShapeMesh` on the compound shape `/house/tv_stand` blocks the simulator Remote API (no timeout) and a client killed mid-call wedges it; restart the simulator | session notes | none, bench note |

## Coverage against the floor plan

`house_truth_map.py` rasterises the wall mesh and the bounding-box footprint of every `/house` shape that crosses the laser plane (z
0.24) at 0.1 m. It is **approximate**: the box footprints are larger than the furniture, the wall mesh is not closed at the laser plane
(so the building footprint is a fixed rectangle, x -0.1 to 12.5, y -3.65 to 5.55) and part of that rectangle is outdoors (the
entrance ramp, the south-east corner). Treat the percentages as indicative. Doors, furniture and the roof are not solid in the scene, so
physical contact is only with the walls; the laser sees furniture and the open door leaves.

## Not covered

Lyrical, the policy pass, the real robot, a mapping run with loop closing, a second charge cycle.
