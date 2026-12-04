# tools/sim_bench/

Local-only helpers that need CoppeliaSim on the host (Art. V): they are never run in CI and the matching tests are skipped
unless `VACUUM_SIM_LIVE=1`. They measure the simulator, build the robot model, check the bridges and docking against ground
truth, set up the House scene copy and take pictures. Start the simulator with `tools/sim.sh` first; the scene file is never
modified (scripts work on the copy or on the running simulator). Each file carries a header with its exact usage; the groups
below name files by prefix. Nothing here was run for this README.

## Resources by group

| Group (files) | Purpose | Runs where |
|---|---|---|
| `bench.py`, `inspect_scene.py` | steps per second of the House scene with `myRobot` (D-11, T004); list scene objects and simulator version (Q-01) | host |
| `build_robot_model.py`, `robot_laser_sweep.lua` | build `myRobotLaserFixed.ttm` from the robot and the P3 laser (see `models/README.md`) | host, fresh simulator |
| `step_rate_probe.py`, `step_rate_matrix.sh`, `laser_sweep_bench.py`, `laser_sweep_bench.sh`, `rss_bisect.py`, `rss_bisect.sh`, `connect_churn_probe.py` | steps/s, memory growth and Remote API connection cost per configuration | host |
| `bridge_live_up.sh`, `bridge_live_start.sh`, `bridge_live_setup.py`, `bridge_live_checks.py`, `bridge_live_pose.py`, `bridge_live_stepping.py`, `bridge_live_freerun.py` | live checks of the `vacuum_sim_bridge` nodes against simulator ground truth | container `bridgelive-jazzy` plus host |
| `nav_live_up.sh`, `live_map_scan.py`, `live_rect_map.py`, `live_cover_run.py` | Nav2 live graph, saved scan maps, one `CoverRoom` run | container plus host |
| `explore_action_probe.py`, `explore_probe.sh`, `test_explore_action_probe.py` | read-only probe of the `/myRobot/explore` action graph (status/feedback QoS, discovery) about every 15 s (after each block ends) into `explore_action_probe.log` (each block costs 3 to 7 `ros2` CLIs run one at a time, so it adds load while discovery under load is the thing studied: set `EXPLORE_PROBE=0` to switch it off, `EXPLORE_PROBE_INTERVAL_S` to change the period; it exits by itself after 6 blocks with both nodes gone); started by `mission_stack.sh` and `map_stack.sh` unless `EXPLORE_PROBE=0`; the test is pure (pytest, no simulator) | container, next to the stack |
| `full_live_up.sh`, `full_live_launch_all.sh`, `full_live_mode_pub.py`, `full_live_monitor.py`, `full_live_place_box.py`, `full_live_stuck.py`, `battery50_launch.sh` | whole-robot live run, stuck scenario, battery threshold run | container `fullrobot-jazzy` |
| `dock_scene_*.py`, `dock_scene_live_check.sh` | add the charging dock to the scene copy, probe the beacon, map and reach checks, shots | host and container |
| `dock_run_up.sh`, `dock_run_stack.sh`, `dock_run_restart.sh`, `dock_run_matrix.sh`, `dock_run_goal.py`, `dock_run_sim.py`, `dock_run_replay_check.py`, `dock_cycle_run.py`, `dock_live_ctl.py`, `dock_live_monitor.py` | the spec 012 docking validation (D-45 acceptance run, supervisor cycle) | container `simdock-jazzy` plus host |
| `solid_walls.py`, `test_solid_walls.py`, `wall_stop_check.py`, `escape_wall_check.py` | make `/house/walls` respondable at run time; wall contact and escape checks | host, container |
| `shots_camera.py`, `shots_nav.py`, `shots_topdown.py` | save camera, costmap and top-down pictures | host or container |

## Written results

| File | Content |
|---|---|
| `DOCKING_SIM_VALIDATION.md` | docking in CoppeliaSim: D-45 acceptance run, solid-walls validation; results before the solid-walls run were obtained with permeable walls |
| `DOCK_SCENE_FACTS.md` | measured facts about the dock in the course scene |
| `BATTERY_50_RUN.md` | battery low threshold 50 percent on the integrated stack |

## Related

| What | Where |
|---|---|
| Wrapper | `tools/sim.sh` ([tools](../README.md)) |
| Models | [`models/README.md`](../../models/README.md) |
| Packages checked | [`vacuum_sim_bridge`](../../src/vacuum_sim_bridge/README.md), [`vacuum_dock`](../../src/vacuum_dock/README.md) |
| Specs | 000 (D-11, D-14), 011, 012 |
| Diagram | `docs/diagrams/f6-dock-flow.mmd` |

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Headless start | crashes on the Kinect render | `SIM_HEADLESS=0 tools/sim.sh start` |
| Reloading a model or a second simulation start in one session | hangs the Remote API | start a fresh simulator per build or per run (`dock_run_restart.sh` avoids stopping the simulation) |
| Shell scripts for containers | run inside `bridgelive-jazzy`, `fullrobot-jazzy` or `simdock-jazzy`, not on the host | read the header for the container name and `docker cp` step |
| Docking results before 2026-12-01 night | permeable walls, no wall claim stands | use `solid_walls.py` and the current section of `DOCKING_SIM_VALIDATION.md` |

## Whole-house mapping run (`demo-map.sh`)

`demo-map.sh auto` runs the autonomous mapping of the House scene end to end (simulator, scene, container, stack, `start`, watch,
`map_saver`, report). Local only. Results, what is autonomous and what is not, and the defects found:
`MAPPING_SIM_VALIDATION.md`. Helpers: `map_stack.sh` (stack inside the container), `map_skeleton.launch.py` (skeleton plus the
supervisor parameters it does not expose), `house_truth_map.py` (approximate floor plan at the laser plane), `map_report.py` (map PNG,
metrics, verdict), `test_map_report.py` (pure tests: `python3 -m pytest tools/sim_bench/test_map_report.py`).
