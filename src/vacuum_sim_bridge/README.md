# vacuum_sim_bridge

CoppeliaSim bridges for the combined model `myRobotLaser.ttm`: `my_robot_scan_node`, `my_robot_vision_node`,
`my_robot_cmd_vel_node`, `my_robot_odometry_node`. Same-name drop-in replacements of the stock IA368II
bridges (Art. II). Start `launch/sim_bridges.launch.py` instead of the stock nodes, never both.

## Plain nodes, not LifecycleNodes (deliberate exception to Art. III)

The stock bridges are plain nodes started by launch and are not managed by the IA368II lifecycle manager.
These replacements keep the same shape so they stay drop-in: nothing in `lifecycle_core.yaml` would configure
or activate them. All state logic is in pure-Python cores; the nodes are thin glue.

## Time stamps

* Message stamps (`header.stamp`, TF) use the node clock (ROS wall time). No `/clock` is published (it would be
  a new topic).
* Odometry velocities use simulation time (`getSimulationTime`) for dt, because the simulator runs at about 1
  to 2 steps/s with the kinect and laser, far from real time.
* Therefore `use_sim_time` must stay `false` (the default) on the bridges and on every node that consumes
  their topics or TF, in every launch. With `use_sim_time: true` and no `/clock`, those nodes never get time.
* Wall-clock timeouts of Nav2 and coverage_server assume about real time; for a slow simulator pass
  `sim_slowdown:=<factor>` to `nav.launch.py` and `coverage.launch.py` (see their READMEs), not `use_sim_time`.
  `sim_bridges.launch.py` takes it too: it scales the beacon's `beam_hold_s` (012-R34).
* Startup "Message Filter dropping message ... earlier than all the data in the transform cache" (Nav2 costmaps,
  observed live at about 0.09x real time): the first scans are stamped before the first dynamic TF
  (`my_robot_odom` -> `base_footprint`) reaches the listener's cache, mostly in the first seconds, occasionally later; it did not
  break any run (goal reached, coverage completed). Deliberately not changed here: stamping the scan further in
  the past would make the early drops worse, stamping it later than the data it was read with would be wrong,
  and buffering scans in the bridge would add latency and still not create TF history that does not exist
  yet. The message filter queue of the costmaps recovers by itself once the TF stream is running.

## Parameters

All robot numbers are parameters with documented defaults in `vacuum_sim_bridge/profile.py`, mirrored in
`config/sim_bridge.yaml` (a test keeps both equal). Extra: `odom_source` (`ground_truth` | `wheels`),
`explicit_sensor_handling` (vision, default false: call `handleVisionSensor` on the kinect rgb and depth before
each frame. Note: the simulator memory leak is the kinect/rgb render_mode 7 (OpenGL3); the fix is on the model
side (render_mode 0) and the bridge needs no handleVisionSensor call. Explicit handling alone only hides the
leak while nobody renders, and then the images are black), `zmq_host`, `zmq_port`, rates.

## Robot profiles (spec 011)

`robot:=<name>` (default `myrobot`) on `sim_bridges.launch.py` and `skeleton.launch.py` selects
`config/robots/<name>.yaml`: `myrobot` (the combined model, equal to the defaults plus `robot_radius_m: 0.18`) and
`p3dx` (Pioneer P3-DX, smoke test only; values marked `PLACEHOLDER (T1105)` are not measured yet). `drive_mode`
(`signals` | `joints`) and `forward_yaw_offset` are the two model differences that were code. `robot_radius_m` is
profile-only: the launch hands it to `coverage_server` and to the Nav2 costmaps. An unknown name fails the launch
with the list of names; a non-empty `params_file` replaces the profile. Loader and validator: `robot_profile.py`.

## Tests

Cores and nodes run without the simulator (fake `SimClient`). `test/test_sim_live.py` needs CoppeliaSim and is
local only: `VACUUM_SIM_LIVE=1 python3 -m pytest -m sim test/test_sim_live.py`.

## Camera frames

The Remote API returns image rows bottom to top and columns left to right, so the defaults are
`camera_flip_vertical: true`, `camera_flip_horizontal: false` (verified live). The published `camera_link` is a
true optical frame (x right, y down, z forward); the simulator's own sensor frame is x left, y up, z forward.

## Driving the model (limits)

The stock `python_controler` clears `leftVel`/`rightVel` after one actuation, so the bridge drives reliably
only with a model variant that holds the signals (being prepared by the sim-operator), or in stepping mode
with one write per step.

## Robustness

* Simulator IO of `my_robot_cmd_vel_node` runs in its own thread and commands are stamped on arrival, because a
  Remote API call takes about one simulation step (0.26 s at 4 steps/s) and would otherwise expire
  `cmd_timeout` (0.5 s) and make the wheels stop and start.
* `ZmqSimClient` has socket timeouts. After any connection failure (including a simulator restart) it drops
  the connection and reconnects on the next call, with log messages; the nodes forget cached handles on error,
  and the odometry restarts from 0.

## Wheel signal writes

`leftVel`/`rightVel` are written with two `setFloatSignal` calls (default): enough with a model variant that
holds the signals. `atomic_wheel_write: true` opts into one `executeScriptString` call; that function does not
exist on the 4.10 `sim` object, so the client treats the missing attribute as an API error, logs one warning and
falls back to the two calls.
