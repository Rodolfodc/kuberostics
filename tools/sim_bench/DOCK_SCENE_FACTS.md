# Dock in the course scene: measured facts

Measured with CoppeliaSim 4.10.0 (build 4100000), ZeroMQ Remote API, on copies of the scenes made by `tools/sim.sh`, GUI display on.
Course material (read only): `Evaluation scene3.2_students.ttt` and `docking_1.ttt`. Course bridge nodes: `charging_base_node.py`,
`battery_node.py`, `docking_node.py`, `bumper_and_velocity_node.py`. Full script text was extracted to the local, ignored `.sim/notes/`
(`dock_scene_inspect.py`); it is course material and is not copied here.

## What implements the dock (Evaluation scene3.2_students.ttt)

| Object | Facts |
|---|---|
| `/chargingBase` | static, non-respondable shape and model base, 13 x 3 x 13.5 cm (x, y, z), at (0.600, -1.070, 0.050), yaw 0 |
| `/chargingBase/ir_beam` | proximity sensor, 0.08 m above the base origin, sensing axis (local z) along base +y (world +y in the course scene, beam yaw 90 deg) |
| `/chargingBase/beacon` | child script (simulation script, Lua), the only code of the dock |
| `/myRobot/dockingSensor` | 1 cm shape (detectable), model base, at robot-frame (0, +0.09, 0.05): ahead of the robot centre (robot front is local +y) |
| `/myRobot/dockingSensor/sensorScript` | cosmetic: rotates an `arrow` dummy to show the angle; the beacon does not use it |
| `/myRobot/battery` | script, 1 s tick, `<h>Battery` float signal (-1 %/s, +1 %/s while charging; the stock model in `models/myRobot.ttm` has the decay set to 0) |
| `/myRobot/forceSensor`, `/myRobot/bumper` | force sensor and shape at robot-frame y = -0.13 (rear) |
| `/myRobot/python_controler` | consumes `<h>leftVel/rightVel` every step, sets joint velocity = -value / 0.05 (wheel radius), reads `<h>Docking`, needs the GUI (simUI) |

Beam (`ir_beam`): pyramid volume, near face 5 x 5 cm, far face 50 cm wide x 5 cm high, range 2.0 m, offset 0.01 m, so +-6.4 deg
(+-7 deg in the course notes), flat (only +-2.5 cm in height around z = 0.13 m). A proximity sensor reports only the NEAREST detectable object.

## Beacon script (summary)

- `Beacon` (Int32 signal, set by the ROS node every 0.1 s) = robot handle. Each step the script gets `/<alias>/dockingSensor` from that handle,
  reads the beam sensor and, only if the detected object is that docking sensor, sets two float signals:
  `<handle>StrengthSignal` = `1 - distance / 2.0` (distance in m from the beam sensor to the front face of the docking sensor) and
  `<handle>RelativeAngle` (rad) = `atan2(dy, dx)` of base minus docking sensor yaw, wrapped to [-pi, pi] (0 = dock straight ahead of the
  docking sensor +x = robot front; positive = dock on the left). Nothing is set outside the beam (signals stay absent).
- Once per simulation second: if the beam sees a robot (parent alias starts with `myRobot`) at distance <= 0.1 m, it sets `<h>Charging` = 1;
  when the robot leaves or the distance is > 0.1 m it sets 0. The battery script consumes (and clears) it.
- The ROS node `charging_base_node.py` reads and CLEARS both signals at 10 Hz and publishes `/myRobot/charging_base/strengthSignal` and
  `/relativeAngle` (Float32), so a topic is silent while the sensor is out of the beam. `battery_node.py` publishes `/myRobot/battery_state`.
- IA368II (pinned) has NO charging_base_node: its `myrobot_server` fabricates the same two topics with random numbers. Nothing in our `src/` reads
  or writes `Beacon`, `StrengthSignal` or `RelativeAngle`.
- `docking_1.ttt` has no dock at all (a robot and a cuboid, one script). Our `models/myRobot.ttm` has the docking sensor shape (detectable) but
  no `sensorScript`/arrow and no beacon. The House scene has no dock object and no script at all.

## Measured on the House scene copy (stock `models/myRobot.ttm` loaded, dock added by `dock_scene_setup.py`)

- RESOLVED (owner decision, Q-38): the Kinect (body 28 x 6 x 4 cm, base and glass) sits 1 cm in front of the docking sensor inside the beam's height band, so with the
  course rule (the beam must hit exactly `/myRobot/dockingSensor`) and the stock model the beam reports the Kinect and no signal appears (all 18 probe poses silent; the beam read
  `/myRobot/kinect` at 0.072 m in the docked pose). The model is NOT changed and the Kinect stays detectable. Instead `dock_scene_setup.py add` installs a relaxed rule in the
  working-copy beacon script (`patch_beacon`, marker `-- bench: relaxed robot rule`): the approach signals are published when the beam hits ANY object of the robot (the detected object is `/myRobot`
  or a descendant), and the Charging rule uses the same test (the original rule looked at the detected object's parent, which is `kinect` for a Kinect hit and fails). The strength no longer
  comes from the beam reading (which would be measured to the Kinect glass, about 1 to 2 cm short): it is `1 - d / 2` with d = distance from the beam sensor to the docking sensor
  centre from the poses minus 0.005 (the front face), so the contract is unchanged (strength = 1 - d/2, d to the docking sensor front face; RelativeAngle from the docking sensor pose,
  positive = dock on the left; a strength below 0 is not published). Objects that are not part of the robot are still ignored.
  Side effect to know: the Kinect is 28 cm wide, so the beam can now see the robot when the docking sensor is just outside the wedge: lateral 0.20 m at d = 1.0 m now gives signals
  (strength 0.493, angle 0.197; before: silent), lateral 0.10 m unchanged. `dock_scene_setup.py unocclude` is kept only as an optional experiment and is not used.
- Probe (`dock_scene_probe.py`, stock model with the Kinect detectable and the relaxed rule; docking sensor centre at distance d along the beam axis, lateral l): strength = 1 - (d - 0.005)/2, i.e. within +0.002 of 1 - d/2
  (0.977 at d 0.05, 0.502 at 1.0, 0.052 at 1.9; identical to the numbers measured with the Kinect hidden); None at d 2.2; lateral 0.10 m at d 1.0 seen (0.500, angle 0.099), 0.20 m seen (0.493, 0.197, see above); relative angle sign: robot turned counter-clockwise by 30 deg
  gives -0.524 (dock on the right), clockwise +0.523; 180 deg gives -3.142 here (+3.141 with the Kinect hidden: the wrap at pi).
  Two cuboids on the beam axis (0.5 m and 1.2 m) with the robot outside the beam: no signal. Docked pose (4.100, 5.216) with the stock model: 0.961 (0.9608 over 4 s, -0.0016 rad).
- Charging flag, caught live (`dock_scene_charge_probe.py`: battery script switched off for the test, flag polled each step, Beacon set): `<handle>Charging` = 1 at simulation time 1.00 s with the stock model docked at
  (4.100, 5.216); without the relaxed Charging rule that path would not fire (parent of the Kinect hit is `kinect`).
- Live on the ROS topics (course `charging_base_node` in a jazzy container, robot driven by our `my_robot_cmd_vel_node` at 0.15 m/s from d = 1.2 m,
  slow simulator): 154 strength messages, each within about +-0.006 of 1 - d/2 against the logged pose (0.403 at d 1.197, 0.914 at 0.170, 0.963 at 0.087); relative
  angle 0.000 on the axis and growing quickly (-0.25, -0.54) in the last centimetres as the sensor passes the dock origin. The `Charging` flag and a CHARGING
  `battery_state` were NOT observed (the sensor spent under 1 s below 0.1 m, the beacon checks once per second; a static docked pose gives distance 0.075 m
  and strength 0.961, i.e. inside the charging condition, but the flag was not caught by polling).
- The dock is not respondable: the robot drives through it and through the kitchen cabinets (the robot went to y = 5.016, past the cabinet face at 4.789).
- Wheel scaling, same model, continuous command, real time: course arithmetic (`/ 0.0975`, then the scene divides by 0.05 again) gives 10.2 times the
  command (v 0.05 -> 0.511 m/s; v 0.02 -> 0.204 m/s; w 0.03 -> 0.304 rad/s, ratio 10.14). `vacuum_sim_bridge` (wheel speed in m/s, radius 0.05
  in the scene): 0.94 (v 0.05 -> 0.047 m/s) and 0.92 (w 0.3 -> 0.275 rad/s). The course `bumper_and_velocity_node` itself was not run: it calls
  `setStepping(True)` without `step()`, which freezes simulation time; its arithmetic was reproduced exactly.
- The stock IA368II `my_robot_cmd_vel_node` is a third path: it sets the joint velocity directly (`wheel_radius` default 0.015) and bypasses the signals.
- One observation not explained: after simulation stop/start cycles the `ir_beam` child once ended 7.5 m away from the base. `dock_scene_setup.py`
  re-asserts the child pose on every run and prints the measured beam axis; read it back after a stop.

## House scene placement facts

- The map origin (0, 0) is inside the wall shape `/house/walls`: the beam reports the wall at 0.01 m, so the default pose (0, 0, yaw 0) gives no signals
  (the setup script prints a WARNING with the first object the beam hits).
- Kitchen north wall (inner face about y = 5.40): fridge front face y = 4.767 for x <= 0.7, then the cabinet run `/house/kitchnet` with a flat front at
  y = 4.789 from the floor up (checked at beam heights 0.03 to 0.20 m, x = 0.8, 0.95, 1.1) to x = 3.6 and beyond: no bare wall at floor level. The island
  `/house/countertop` (x 0 to 2.8) stops a beam from the cabinet line at 1.313 m; stools `/house/stool[3]`/`[4]` at x = 0.4 / 1.4, y = 3.845.
- West end (placed first, replaced on owner request): `add --x 0.90 --y 4.773 --yaw -90`, dock on the cabinet front at y 4.789 next to the fridge, 1.313 m of
  beam to the island. Docked-pose signals 0.961 / -0.003. Reachability to (3.35, -1.75): 10.2 m (radius 0.16), 10.0 m (0.25).
- Chosen (current default of the script): kitchen north wall, east end, `dock_scene_setup.py add` (x 4.10, y 5.386, yaw -90) then `dock-robot`.
  Thin-cylinder collision probes at z 0.1 (1 cm grid): the cabinet run `/house/kitchnet` ends at x 3.80; a true wall face `/house/walls` at y = 5.40 (same at
  z 0.05, 0.1, 0.3, 1.0) runs from x 3.81 to a 9 cm thick partition between x 4.40 and 4.50 that runs south from the wall to y 3.91: a bare pocket 0.59 m wide.
  Dock at x 4.10 (pocket centre), back on the wall (5.386 + 0.015 = 5.401), beam axis world -y; the beam is clear over its whole 2.0 m (it ends at the
  counter with the coffee maker, about y 3.4); the robot (radius 0.16) spans x 3.94 to 4.26: 0.14 m to the cabinet end and to the partition.
  Poses read back with the simulation stopped: `/chargingBase` (4.100, 5.386, 0.050) yaw -180 deg (beam axis (0, -1)); `/myRobot` (4.100, 5.216, 0.080) yaw 0,
  front (docking sensor) toward the dock, sensor 0.080 m from the beam origin, no robot shape colliding with `/house`, beam sees the docking sensor at 0.075 m.
  Live (stepping, `Beacon` set each step, 40 steps): StrengthSignal 0.9617 (1 - 0.075/2), RelativeAngle -0.0016 rad; `Charging` not caught.
- Reachability of the east pocket (`dock_scene_reach.py`, 0.1 m grid, cylinder footprint vs `/house`): from the docked robot to the living room start
  (3.35, -1.75) a path exists, 9.2 m for radius 0.16 m and 9.1 m for 0.25 m (at 0.25 the start cell itself is blocked: the pocket is 0.59 m wide).
- Pictures (`dock_scene_shots.py`, temporary vision sensor and marker shapes, removed afterwards; local, in `.sim/shots/`): kitchen top-down, oblique,
  whole house top-down with a magenta/yellow disc above the dock.

## Local-only helpers (all need a simulator; Art. V)

`dock_scene_inspect.py` (object and script dump), `dock_scene_setup.py` (`export`, `add`, `unocclude`, `dock-robot`; works only on `.sim/scene-<port>.ttt`),
`dock_scene_probe.py`, `dock_scene_wheel_scale.py`, `dock_scene_reach.py`, `dock_scene_drive_log.py`, `dock_scene_topics_probe.py`, `dock_scene_live_check.sh`, `dock_scene_shots.py`, `dock_scene_charge_probe.py`.
