# vacuum_sim_bridge (Python package)

Bridge nodes, their pure cores, the simulator client and the robot profile loaders.

## What it does

Each `*_node.py` is a thin plain `Node` that reads or writes the simulator through an injected `SimClient` and converts with a pure `*_core.py`. `sim_client.py` is the only module that imports the ZeroMQ client (lazily). Runs next to CoppeliaSim on the host side of the graph; tests use `test/fakes.py` instead.

## Layout

| File | Role | Main classes/functions | Kind |
|---|---|---|---|
| `sim_client.py` | `SimClient` protocol (handles, poses, joints, signals, vision reads) and the ZMQ implementation with lock, timeouts, reconnect | `SimClient`, `ZmqSimClient`, `is_api_error` | adapter |
| `profile.py` | robot numbers with documented defaults and conventions (model +Y forward, `base_link` REP-103) | `RobotProfile`, `profile_fields` | pure |
| `robot_profile.py` | load, validate, resolve `config/robots/<name>.yaml` | `load_profile`, `validate`, `available_robots`, `profile_path`, `resolve_params_file`, `robot_radius_m`, `ProfileError` | pure |
| `dock_profile.py` | the optional `dock.*` block: keys, validation, map-frame poses | `DockProfile`, `dock_fields`, `split_dock_keys`, `check_keys`, `world_to_map`, `wrap_angle` | pure |
| `geometry.py` | pose helpers | `wrap_angle`, `yaw_from_quaternion`, `quaternion_from_yaw` | pure |
| `wheel_core.py` | Twist to wheel speeds with clamping and command timeout | `WheelCommandCore`, `joint_velocities` | pure |
| `odometry_core.py` | two odometry sources, simulation time | `WheelOdometry`, `GroundTruthOdometry`, `OdomState` | pure |
| `scan_core.py` | raw laser data to `LaserScan` fields | `convert_scan`, `ScanData` | pure |
| `camera_core.py` | vision buffers to oriented arrays | `convert_rgb`, `convert_depth` | pure (numpy) |
| `beacon_core.py` | scene dock script signals to (strength, angle) with hold | `BeaconBridge`, `beam_hold_for` | pure |
| `node_support.py` | profile to ROS parameters, connection parameters, client creation, static TF | `declare_profile`, `declare_connection`, `make_client`, `static_transform` | ROS glue |
| `scan_node.py`, `vision_node.py`, `cmd_vel_node.py`, `odometry_node.py`, `charging_base_node.py` | the five executables (`my_robot_*_node`) | `ScanNode`, `VisionNode`, `CmdVelNode`, `OdometryNode`, `ChargingBaseNode` | ROS glue |

## How it works

- Parameters: nodes declare every `RobotProfile` field with its default, so nothing is hard-coded elsewhere; `robot_profile.validate` takes the allowed keys from `profile_fields()` so validator and nodes cannot drift.
- Beacon: the scene script sets `<handle>StrengthSignal` and `<handle>RelativeAngle` while the beam hits the robot; only the strength is cleared by the bridge, so a present strength implies an angle from the same or a newer step. `BeaconBridge.poll` returns (0.0, 0.0) for no beam and repeats the last valid pair for `hold_s`.
- Wheel write: two `setFloatSignal` calls by default; `atomic_wheel_write` is opt-in.

## Tests

Covered by `../test/` (see its README).

## Specs and requirements

001-R23, 011-R01 to R10, 012-R25, R34, R35, D-06, D-27, D-37, D-41.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Importing `sim_client` in tests | the ZMQ package is imported only inside `ZmqSimClient` | keep it lazy |
| `charging_base_node.py` and others | plain `Node`, not lifecycle (D-27) | do not add them to `lifecycle_core.yaml` |
