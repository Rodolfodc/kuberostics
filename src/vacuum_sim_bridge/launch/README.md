# vacuum_sim_bridge/launch

## What it does

`sim_bridges.launch.py` starts the bridges with the same executable and node names as the stock IA368II ones (so start this or the stock nodes, never both). Needs the simulator running with the GUI and ZMQ on port 23000.

## Layout

| File | Role | Main functions | Kind |
|---|---|---|---|
| `sim_bridges.launch.py` | starts `my_robot_scan_node`, `my_robot_vision_node`, `my_robot_cmd_vel_node` (remap `/cmd_vel` -> `/myRobot/cmd_vel`), `my_robot_odometry_node`, and the beacon node when wanted | `resolve_params`, `_bridges`, `_wants_beacon`, `generate_launch_description` | launch |

| Argument | Default | Meaning |
|---|---|---|
| `robot` | `myrobot` | profile `config/robots/<robot>.yaml`; unknown name fails and lists the names |
| `params_file` | empty | non-empty replaces the profile |
| `odom_source` | `ground_truth` | `ground_truth` or `wheels` |
| `beacon` | `sim` | `sim` also starts `my_robot_charging_base_node`; `ia368ii` does not |
| `sim_slowdown` | 1.0 | scales only the beacon `beam_hold_s` (012-R34) |

## How it works

The beacon node starts only if the resolved profile has a `dock.*` block; otherwise a warning is logged and nothing starts.

## Tests

| File | Covers | Requirements |
|---|---|---|
| `test/test_launch.py` | same executables and names, cmd_vel remapped | 001-R23, D-06 |

## Specs and requirements

001-R23, 011-R01, 012-R34, D-06, D-41.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `beacon` other than `sim`/`ia368ii` | `ValueError` at launch | use a valid value |
| `use_sim_time` | must stay false | do not set it |
