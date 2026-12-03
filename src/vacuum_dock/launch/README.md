# vacuum_dock/launch

Launch file of the docking package.

## What it does

`dock.launch.py` starts one dock strategy alone, without the rest of the skeleton: the nodes of its manifest, `dock_monitor`, and one Nav2 lifecycle manager per manager the nodes belong to (`lifecycle_manager_core`, `lifecycle_manager_nav`) with `autostart`. The beacon, the mux and the simulator are not started: feed `/myRobot/charging_base/strengthSignal` from a bag, the fake world of the conformance tests, or `ros2 topic pub`. The conformance suite starts this launch as a subprocess.

## Layout

| File | Role | Main functions | Kind |
|---|---|---|---|
| `dock.launch.py` | arguments `dock_strategy` (default `stub`), `robot` (default `myrobot`, needs a `dock.*` profile block), `sim_slowdown` (default 1.0) | `generate_launch_description`, `_start` | launch (uses `launch_support`) |

## How it works

- Loads the robot profile via `vacuum_sim_bridge.robot_profile`; a profile without `dock.*` aborts the launch.
- Decides through `launch_support.decide(name, 'sim', True, log)`; an unknown name fails with the list of available names. For `ia368ii` it starts nothing.
- `opennav` needs Nav2 `NavigateToPose` from elsewhere.

## Tests

`test/test_launch_support.py` (012-R20, R23, R24, R71).

## Specs and requirements

012-R26, D-44.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Profile without `dock.*` | launch raises | use a profile with the dock block |
| Strategy `opennav` | no `NavigateToPose` here | provide Nav2 elsewhere |
| Managers started here | `bond_timeout` 0.0, `service_timeout` 60 s | none |
