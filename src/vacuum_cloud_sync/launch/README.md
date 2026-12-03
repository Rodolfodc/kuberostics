# launch (vacuum_cloud_sync)

## What it does

`cloud_sync.launch.py` starts the `cloud_sync` node and, by default, its own `lifecycle_manager_optional`. The skeleton launch includes it with `with_manager:=false` and owns the manager itself.

## Layout

| File | Role | Main functions | Pure or glue |
|---|---|---|---|
| `cloud_sync.launch.py` | node `cloud_sync` plus optional manager | `cloud_sync_actions(with_manager, params_file, policy_path)` (pure function of its inputs), `_build`, `generate_launch_description` | launch glue |

## ROS interface

| Argument | Default | What it starts |
|---|---|---|
| `with_manager` | true | `lifecycle_manager_optional` (`autostart: true`, `bond_timeout: 0.0`, `service_timeout: 60.0`, `node_names: [cloud_sync]`); anything but true or false raises |
| `params_file` | empty | extra parameters file (broker host, `weights_url`, `robot_id`) |
| `policy_path` | empty | resolved to an absolute path by `resolve_policy_path` and passed as the last parameter, so it wins over the file |

## How it works

Run: `ros2 launch vacuum_cloud_sync cloud_sync.launch.py [with_manager:=false] [params_file:=<yaml>]`.
The manager has the same name as the one in the detection launch, so a launch running both passes
`with_manager:=false` to both and runs one manager listing both chains.

## Tests

| File | What it covers | Requirements |
|---|---|---|
| `../test/test_cloud_sync_launch.py` | structure of the launch (built, not launched) | 009b-R01, R07 |

## Specs and requirements

009b-R01, R07; D-09, D-32.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Two managers named `lifecycle_manager_optional` | clash | use `with_manager:=false` on one launch |
