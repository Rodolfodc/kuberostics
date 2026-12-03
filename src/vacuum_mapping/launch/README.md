# vacuum_mapping/launch

Launch file of the optional exploration module.

## What it does

Runs `exploration_server` alone (Art. III.1). It is NOT part of any default launch: autonomous exploration is optional and late, teleoperated mapping with `map_file` is the default. Inputs (`/map`, TF `map -> base_link`, Nav2 `/navigate_to_pose`) come from elsewhere or from test fakes. There is no mapping or SLAM launch file on main.

## Layout

| File | Role | Main functions | Pure or ROS |
|---|---|---|---|
| `exploration.launch.py` | starts `exploration_server` as a `LifecycleNode`; `autostart:=true` (default) configures and activates it; `map_loaded:=false` (default) is passed as a bool parameter | `generate_launch_description` | launch |

## How it works

With `autostart:=true`, an `OnProcessStart` handler emits configure and an `OnStateTransition` handler (configuring to inactive) emits activate. In a full bring-up `lifecycle_manager_core` does the transitions, so use `autostart:=false`. `map_loaded:=true` is what a mapping launch would pass with `map_file` (003-R06): `explored` is then true.

## Tests

`../test/test_exploration_launch.py` (launch_testing: 003-R10, R13, R26, R31).

## Specs and requirements

003-R06, R13, R26; Art. III.1.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Two lifecycle drivers (autostart and manager) | conflicting transitions | pass `autostart:=false` under `lifecycle_manager_core` |
