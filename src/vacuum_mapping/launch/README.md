# vacuum_mapping/launch

Launch files: `mapping.launch.py` (SLAM or saved map, spec 003) and `exploration.launch.py` (optional exploration module).

## What it does

Runs `exploration_server` alone (Art. III.1). It is NOT part of any default launch: autonomous exploration is optional and late, teleoperated mapping with `map_file` is the default. Inputs (`/map`, TF `map -> base_link`, Nav2 `/navigate_to_pose`) come from elsewhere or from test fakes.

`mapping.launch.py` starts `slam_toolbox` (with `map_saver`) when `map_file` is empty, or `map_server` plus a static `map -> my_robot_odom` from the recorded start pose when it is set; `room_segmenter` runs in both. Normally `skeleton.launch.py mapping:=true` includes it and `lifecycle_manager_core` starts the nodes. Parameters: `config/slam_toolbox.yaml` (loop closing off); limits in `../README.md`, "SLAM limits".

## Layout

| File | Role | Main functions | Pure or ROS |
|---|---|---|---|
| `mapping.launch.py` | SLAM or `map_file` mode plus `room_segmenter`; args `map_file`, `map_name`, `maps_dir`, `slam_params_file`, `sim_slowdown` | `generate_launch_description`, uses `core/mapping_plan.py` | launch |
| `exploration.launch.py` | starts `exploration_server` as a `LifecycleNode`; `autostart:=true` (default) configures and activates it; `map_loaded:=false` (default) is passed as a bool parameter | `generate_launch_description` | launch |

## How it works

With `autostart:=true`, an `OnProcessStart` handler emits configure and an `OnStateTransition` handler (configuring to inactive) emits activate. In a full bring-up `lifecycle_manager_core` does the transitions, so use `autostart:=false`. `map_loaded:=true` is what a mapping launch would pass with `map_file` (003-R06): `explored` is then true.

## Tests

`../test/test_exploration_launch.py` (launch_testing: 003-R10, R13, R26, R31); `../test/test_mapping_slam_launch.py` (003-R05) and `../test/test_mapping_map_file_launch.py` (003-R06, R18, R27), both with a synthetic robot, no simulator.

## Specs and requirements

003-R05, R06, R13, R26, R27; Art. III.1.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Two lifecycle drivers (autostart and manager) | conflicting transitions | pass `autostart:=false` under `lifecycle_manager_core` |
