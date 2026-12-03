# vacuum_sim_bridge

CoppeliaSim bridges for the combined robot model: four same-name drop-in replacements of the stock IA368II bridges plus the simulated charging-base beacon.

## What it does

- Simulator side of the chain: CoppeliaSim (host, ZeroMQ Remote API, port 23000) <-> these Python nodes <-> ROS. `/myRobot/cmd_vel` (from `twist_mux`) is remapped onto `/cmd_vel` of `my_robot_cmd_vel_node`, which drives the wheel signals.
- It publishes the frozen sensor topics (`/scan`, `/camera`, `/camera_depth`, `/myrobot/odom`) and TF, so the rest of the system never talks to the simulator.
- Start `launch/sim_bridges.launch.py` instead of the stock nodes, never both. Needs CoppeliaSim running with the GUI; ask the sim-operator.
- All state logic is in pure cores; the nodes are thin glue over an injected `SimClient`.
- Plain `Node`s, not `LifecycleNode`s: a deliberate exception to Art. III (D-27), because the stock bridges are plain and drop-in.

## Layout

| Path | Role | Kind |
|---|---|---|
| `vacuum_sim_bridge/` | the Python package, see its README | pure cores + ROS glue |
| `launch/sim_bridges.launch.py` | starts the bridges, see `launch/README.md` | launch |
| `test/` | pytest suite, see its README | tests |
| `config/sim_bridge.yaml` | all bridge parameters at their documented defaults (a test keeps it equal to `profile.py`) | data |
| `config/robots/myrobot.yaml` | profile of the combined model: defaults plus `robot_radius_m: 0.18` and the `dock.*` block | data |
| `config/robots/p3dx.yaml` | Pioneer P3-DX profile, smoke test only; values marked `PLACEHOLDER (T1105)` are not measured | data |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/` | ament_python package; five console scripts; `setup.cfg` registers the pytest marker `sim` | build |

## ROS interface

Contract: `specs/000-system/contracts/topics.yaml` (topic owners, TF section, `sim_bridge` parameter block).

| Node | Name | Type | Direction | Purpose |
|---|---|---|---|---|
| `my_robot_scan_node` | `/scan` | `sensor_msgs/LaserScan` | out | laser from `distSignal` |
| `my_robot_vision_node` | `/camera` | `sensor_msgs/Image` (rgb8) | out | kinect RGB |
| `my_robot_vision_node` | `/camera_depth` | `sensor_msgs/Image` (32FC1, m) | out | kinect depth |
| `my_robot_cmd_vel_node` | `/cmd_vel` (launch remaps to `/myRobot/cmd_vel`) | `geometry_msgs/Twist` (unstamped) | in | wheel command |
| `my_robot_odometry_node` | `/myrobot/odom` | `nav_msgs/Odometry` | out | odometry |
| `my_robot_odometry_node` | TF `my_robot_odom` -> `base_footprint` -> `base_link` | tf2 | out | dynamic and static (z = `footprint_to_base_z`) |
| `my_robot_scan_node` / `my_robot_vision_node` | TF `base_link` -> `laser_link` / `camera_link` | tf2 static | out | sensor mounts |
| `my_robot_charging_base_node` | `/myRobot/charging_base/strengthSignal`, `.../relativeAngle` | `std_msgs/Float32` | out | beacon, 0.0 = no beam |

| Parameter | Default | Meaning |
|---|---|---|
| every `RobotProfile` field (wheel, scan, camera, frames, paths) | `profile.py` | robot numbers; `config/sim_bridge.yaml` mirrors them |
| `zmq_host`, `zmq_port` | `localhost`, 23000 | Remote API connection |
| `atomic_wheel_write` | false | one `executeScriptString` call instead of two `setFloatSignal`; absent on 4.10, falls back with a warning |
| `rate_hz` | 10 (scan, vision), 20 (odometry) | publish rate |
| `write_rate_hz` | 20 | wheel signal rewrite rate (cmd_vel node) |
| `odom_source` | `ground_truth` | or `wheels` (integrated joints) |
| `explicit_sensor_handling` | false | vision: call `handleVisionSensor` before each frame |
| `beam_hold_s` | 0.5 | beacon: repeat the last valid pair this long; the launch scales it by `sim_slowdown` |
| `dock.*` | `DockProfile` defaults | dock block, beacon node only; its absence is fatal there |

## How it works

- Time: message stamps use the node clock (wall time); no `/clock` is published. Odometry velocities use simulation time for dt. Therefore `use_sim_time` must stay false on the bridges and on every consumer; for a slow simulator pass `sim_slowdown` to the launches instead.
- `my_robot_cmd_vel_node` does simulator IO in its own thread and stamps commands on arrival, because a Remote API call takes about one simulation step and would expire `cmd_timeout` (0.5 s). It rewrites the signals every cycle (the model clears them) and zeroes them when commands stop.
- `ZmqSimClient` has socket timeouts and reconnects on the next call after any failure; nodes forget cached handles on error and the odometry restarts from 0.
- Camera rows come bottom to top from the Remote API: `camera_flip_vertical: true`, `camera_flip_horizontal: false`. `camera_link` is a true optical frame (x right, y down, z forward).
- Robot profiles (spec 011): `robot:=<name>` selects `config/robots/<name>.yaml`; the profile keys must be exactly those of `RobotProfile` plus `robot_radius_m` (handed by the launch to `coverage_server` and the costmaps) and the optional all-or-nothing `dock.*` block. A non-empty `params_file` replaces the profile.
- With `beacon:=sim` this package owns the beacon topics (the launch remaps the stock `myrobot_server` outputs to sinks); with `beacon:=ia368ii` the stock server publishes random values.

## Tests

See `test/README.md`. All but `test_sim_live.py` run without the simulator: `scripts/test-docker.sh [jazzy|lyrical]`. Live: `VACUUM_SIM_LIVE=1 python3 -m pytest -m sim test/test_sim_live.py` from this folder (local only, Art. V).

## Specs and requirements

001-R23 (bridges), spec 011 (robot profiles, 011-R01 to R10), spec 012 (beacon and dock profile: 012-R25, R34, R35), D-06, D-07, D-27, D-41, Q-03 (odometry source).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `use_sim_time: true` on a bridge or consumer | no `/clock`, nodes never get time | keep false (default) |
| Startup "Message Filter dropping message ... earlier than all the data in the transform cache" (Nav2) | first scans precede first dynamic TF; recovers by itself, no run broken | deliberately not changed here |
| Stock `python_controler` clears `leftVel`/`rightVel` after one actuation | wheels drive reliably only with a model variant that holds signals, or with one write per step | use the sim-operator's model variant |
| Kinect `render_mode 7` (OpenGL3) | simulator memory leak; fix is model side (render_mode 0). Explicit handling alone hides the leak and images turn black | fix the model, not the bridge |
| `odom_source: wheels` | valid only while a wheel turns less than half a revolution between polls | prefer `ground_truth` |
| Profile without `dock.*` | no beacon; launch logs a warning, the node alone fails at startup | expected for `p3dx` |
| Both stock bridges and this launch | duplicate publishers | start only one |
