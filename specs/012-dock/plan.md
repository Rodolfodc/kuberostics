# 012: Plan (revision 2: Nav2 `opennav_docking` as the default strategy)

Requirements are in `spec.md` (IDs `012-Rxx`, decisions D-37 to D-45, questions Q-27 to Q-45). Diagram:
`docs/diagrams/f6-dock-flow.mmd` (rendered in `docs/diagrams/render/`). The verified facts about `opennav_docking` on both
distros are in the spec; this plan does not repeat them.

## Architecture in one picture

```
behaviour_server (IA368II) ──mode──▶ supervisor ──DockRobot goal (/myRobot/dock), submode DOCKING──▶ docking_server
                                       │ (direct, no wrapper)                  (stock opennav_docking, lifecycle_manager_nav)
                                       └─ UndockRobot (/myRobot/undock), optional                   │            │
                                                                       staging: NavigateToPose ◀────┘            │ final approach
                                                       Nav2 controller_server ─▶ mux/nav (60)                      ▼
my_robot_charging_base_node ─▶ charging_base/{strengthSignal,relativeAngle} ─▶ dock_pose_estimator ─▶ /myRobot/dock/detected_pose
 ▲ (float signals from the scene dock)        └──▶ behaviour_server (> 0.8 gives CHARGING)           docking_server ─▶ mux/docking (40)
 └ myrobot_server outputs remapped to legacy sinks; autodocking_server output to legacy/docking_cmd_vel
```

`twist_mux` stays the only publisher on `/myRobot/cmd_vel` (D-03). The plug-in point is the node behind the action pair
`/myRobot/dock` and `/myRobot/undock`.

## What changed from revision 1 (and what it saves)

Dropped, because `opennav_docking` provides them: our `Dock.action` and the `dock_server` wrapper, the phase machine,
`BeamApproach`, `ProgressWatchdog`, `BeaconFilter` as a class, `TimedManeuver`, `rotate_toward`, the reacquire recipe, the
Nav2 phase code, the UNDOCK code. Kept: contract, conformance suite, supervisor rows, beacon bridge, scene dock, profile
block. Added: `dock_pose_estimator` (small), the generated server configuration, packaging of `opennav_docking`, and
integration and tuning of the stock server. Honest estimate: about 40 percent less code to write; the risk moves from "our
controller works" to "the stock server's unread `.cpp` behaviour fits our beacon and our Nav2 pocket" (the unverified list in
the spec; T1216 is the gate).

## Packages and files

| Package | Content | Owner |
|---|---|---|
| `vacuum_dock` (new, `ament_python`) | `core/strategy.py` (manifests, discovery, hosting, 012-R70), `dock_monitor` node, `dock_strategy_check` script, built-in manifests `ia368ii` and `opennav`, `core/beacon_pose.py` (`BeaconPoseEstimator`, pure), `core/dock_config.py` (database, staging offset and params-file generation from the profile, `sim_slowdown` scaling, `resolve_dock_strategy`; pure), `core/site_check.py`; node `dock_pose_estimator` (lifecycle); `launch/dock.launch.py`; `config/opennav_docking.yaml`; `exec_depend` `opennav_docking` | ros-dev |
| `vacuum_dock_example` (new) | the worked example and stub: one manifest, one `docking_server` node, README | ros-dev |
| `vacuum_sim_bridge` | `my_robot_charging_base_node` and pure `beacon_core.py`; `robot_profile.py` gains `dock_block()`; `config/robots/*.yaml` gain `dock.*` | ros-dev |
| `vacuum_supervisor` | rows of 012-R50 to R58; `DockRobot` and `UndockRobot` action clients | ros-dev |
| `vacuum_bringup` | `skeleton.launch.py` arguments `dock_strategy`, `beacon`; the `IA368II_REMAPS` entries; `lifecycle_core.yaml`, `lifecycle_nav.yaml`, `node_classification.yaml` | ros-dev |
| `vacuum_contract_tests` | `test_dock_conformance.py` and its fake world `dock_world.py` | ros-dev |
| `tools/sim_bench/` | `dock_scene_setup.py`, `dock_beacon.lua`, live docking run | sim-operator |
| images, CI | `opennav_docking` installed through rosdep in both images; CI time and size checked | devops |

Strategies are found through their manifests (`dock_strategy.yaml`, spec "Plug and play", D-44), not through a list of ours.
The built-in manifests (`ia368ii`, `opennav`) are in `vacuum_dock`; the worked example is the separate package
`vacuum_dock_example`.

Provisioning a new strategy on the robot (owner decision c, D-44): copy `vacuum_dock_example`, rename, implement the
`docking_server` node, write the manifest, build it in the workspace; run `ros2 run vacuum_dock dock_strategy_check <name>`;
then `dock_strategy:=<name>`. No change to the supervisor, the mux, the manager lists or `topics.yaml` is needed (R71).

## Plug-and-play mechanics

- **Pure code in `vacuum_dock/core/strategy.py`** (style of spec 011 `robot_profile.py`): `available_strategies`,
  `resolve_strategy`, `StrategyError`, manifest validation, `manager_node_lists(strategy, base_lists)` (adds the strategy's
  nodes to the `nav` or `core` list, or declares the `own` manager), `scaled_params(strategy, sim_slowdown)`.
- **Launch:** `skeleton.launch.py` and `dock.launch.py` call these helpers once and build the nodes, remaps and manager
  lists from the result. The `lifecycle_core.yaml` and `lifecycle_nav.yaml` node lists become generated at launch for the
  dock entries only; the rest of the lists stays static. The sequencer's `managers` parameter gets the `own` manager appended
  after `nav` (optional-class, Q-44).
- **`dock_monitor`** (lifecycle, core): subscribes to the action status and feedback topics of `/myRobot/dock` and
  `/myRobot/undock` and publishes the common telemetry, so a stock server or a third-party strategy needs none (R72).
- **`dock_strategy_check`**: a console script that runs `test_dock_conformance.py` (pytest) with `DOCK_STRATEGY_UNDER_TEST`
  set, against the fake world; one line per test and a report file.
- **Conflicts** with Art. I (Q-45), the sequencer (Q-44), and the static manager lists are listed in the spec.

## `dock_pose_estimator`

Pure `BeaconPoseEstimator.estimate(strength, angle, robot_pose_in_map)` returns the docked base pose or `None`:
`d = beam_range_m * (1 - strength)`; beam origin = sensor position (robot pose plus `sensor_forward_m` along the heading) plus
`d` along the heading rotated by `angle`; docked base pose = beam origin plus the fixed profile vector (docked base minus beam
origin). Yaw is `dock.docked_base_yaw`, never derived. Staleness (0.6 s) and "0.0 is no beam" live in the node, as a few
lines. The node is a lifecycle node in `lifecycle_manager_core` (it holds a timer, subscriptions and a publisher). The
reusable math is the class; the node only wires topics (D-18 to D-20) and publishes the 1 Hz telemetry.

## The generated server configuration

`dock_config.py` takes the `DockProfile` and the `sim_slowdown` factor and returns the parameter dict that is merged with
`config/opennav_docking.yaml` by the launch (the pattern `nav.launch.py` uses for Nav2 parameters): the dock database
entry, `staging_x_offset`, the scaled timeouts. A unit test compares the output with the profile; a launch test checks that
the node starts with it on both distros. The conventions that the sources define (the sign of `staging_x_offset`, the
meaning of the dock yaw) are checked once in T1216 by a fake-world run and then frozen in a test.

## Supervisor rows (amendment A3, 012-R50 to R58)

| State | Event | Action | New state |
|---|---|---|---|
| NONE / COVERING | mode AUTODOCKING, submode NONE (level-triggered, 012-R50), lock off, attempts left, `dock_goal_enabled` | cancels `cover_room` (001-R21), sends `DockRobot` | DOCKING |
| DOCKING | mode AUTODOCKING to CHARGING, or CHARGING to CHARGED | nothing (D-39) | DOCKING |
| DOCKING | result `success` | INFO `DOCKED` | NONE |
| DOCKING | result failure, attempts left | waits `dock_retry_delay_s`, sends a new goal | DOCKING |
| DOCKING | result failure, attempts exhausted | ERROR `DOCK_FAILED` with the error code; no further goal in this episode | NONE |
| DOCKING | mode CLEANING, IDLE or unknown | cancels the goal (the stock server ignores the mode) | NONE |
| NONE (docked) | mode CLEANING (`start` from CHARGED, CHARGING or AUTODOCKING, or a charge ending in CLEANING) | sends `UndockRobot` (D-43, 012-R58) | DOCKING (reason undock) |
| DOCKING (undock) | result success | sends `cover_room` (or `Explore`); docked flag cleared | COVERING |
| DOCKING (undock) | result failure, attempts left | retry after `undock_retry_delay_s` | DOCKING |
| DOCKING (undock) | failure, attempts exhausted, or `StuckEvent` counted | ERROR `UNDOCK_FAILED`, no coverage goal, robot stays docked | NONE |
| DOCKING | `StuckEvent` | cancels the goal, sends `escape` | ESCAPING (resume DOCKING) |
| ESCAPING | escape succeeded; resume DOCKING with mode AUTODOCKING, CHARGING or CHARGED, or the mode became AUTODOCKING during an escape that began in CLEANING | new goal, one attempt counted | DOCKING |
| DOCKING | no feedback or status for `dock_feedback_stale_s` | cancels the goal, one failed attempt | DOCKING or NONE |
| any | `dock_goal_enabled` false | rows as before this spec (012-R57) | - |

The attempt counter resets when the mode leaves {AUTODOCKING, CHARGING, CHARGED}. The `stop` request of 005-R30 is unchanged
(Q-27).

## Wiring in `skeleton.launch.py` (012-R20 to R25)

- `skeleton.launch.py` starts each IA368II node by itself and gives each executable its own remaps in `IA368II_REMAPS`
  (read 2026-11-29). The `autodocking_server` entry changes from `mux/docking` (D-05) to `/myRobot/legacy/docking_cmd_vel`
  when the strategy is not `ia368ii`; with `beacon:=sim` the `myrobot` entry gains the two charging-base remaps to the legacy
  sinks. They stay **node-scoped**: a group-wide remap would also point `behaviour_server` at the sink. That `myrobot_server`
  uses absolute topic names was read (`myrobot_server.py` lines 63-65); the remap itself is unverified until T1211 runs it.
- `docking_server` starts with the remaps `cmd_vel` to `/myRobot/mux/docking`, `dock_robot` to `/myRobot/dock`,
  `undock_robot` to `/myRobot/undock`, `battery_state` to `/myRobot/battery_state`, `detected_dock_pose` to
  `/myRobot/dock/detected_pose` (the first three verified on both distros).
- `lifecycle_nav.yaml` and the sequencer: `docking_server` is added to the nav manager list only when the strategy is not
  `ia368ii`; because the node list is a file, the launch writes it with or without the entry (as the sequencer does for
  `managers`).
- The `dock.*` block is read once by the pure helper and handed to the estimator and to the configuration generator.

## Scene dock (012-R40 to R42)

1. `tools/sim.sh start` copies `scene_house.ttt` to `.sim/scene-<port>.ttt`; the setup script connects to that running copy.
2. The dock model `/chargingBase` already exists (PR #84: world (4.100, 5.386, 0.050), yaw -180 deg, beam along world -y, not
   respondable). The script verifies it against the profile (a plain box only if missing), installs a child simulation
   script (`dock_beacon.lua`) that each step gets the pose of `dock.sensor_path`, computes `d` and the bearing, writes
   `<h>StrengthSignal` and `<h>RelativeAngle` (or 0.0 outside the wedge), and answers for any object of the `/myRobot` tree (the Kinect no longer occludes the beam, 012-R35; the model is not
   changed; strength from poses to the docking sensor front face, `1 - (d - 0.005) / 2`). Script API names come from `dock_scene_inspect.py`: unverified until run.
3. It runs `check_dock_site` on a saved map when one is given, prints and saves the YAML block (R42), saves
   `.sim/house_dock.ttt`. `scene_house.ttt` is untouched.

Placement facts: beam origin world (4.100, 5.386); docked base (4.100, 5.216) facing +pi/2; staging pose (4.100, 4.216) at
`staging_distance_m` 1.0; pocket 0.59 m wide, margin about 0.11 m per side, wholly inside the 0.35 m inflation; the robot
starts docked, so the mandatory UNDOCK (D-43) is on the main path and coverage never plans from the dock. A staging pose in front of the pocket and the
approach with the real server are validated (T1223); a failure changes parameters, not the dock position.

## Testing strategy

- Pure first: estimator core, `dock_config`, `site_check`, `beacon_core`, `resolve_dock_strategy`, supervisor rows.
- The conformance suite is written **before** any strategy (red), then the stub makes it green, then the stock server with
  our configuration (Art. IV.2). The same file is the acceptance test of a third-party strategy. A row the stock server fails
  is a finding, resolved by configuration, a supervisor rule or a recorded exemption.
- The fake world (`dock_world.py`) is shared by the node tests, the conformance suite and `dock.launch.py` (Art. III.1).
- Simulator runs are local and marked: strength-versus-distance table, 5 dockings from 3 start poses, the stuck-detector
  interaction, the pocket approach.

## Schedule and cut line (today 2026-11-29, deadline 2026-12-04 23:59)

1. **Day 1 to 2:** contract batch, conformance suite red, `vacuum_dock_example`, manifests and discovery, supervisor rows, launch selector with `ia368ii`
   packaging of `opennav_docking` in the images (devops); the default is `opennav` from the first merge (T1220), `ia368ii` selectable.
2. **Day 2 to 3 (parallel):** beacon bridge, profile, scene setup; first live check `dock_strategy:=ia368ii beacon:=sim` (the
   placeholder controller on the real beam proves the beacon and the remaps).
3. **Day 3 to 4:** estimator and the stock server in the fake world (T1216), then in the simulator (T1223, T1218).
4. **Day 4 to 5:** live docking run and the acceptance report (T1228): validated or not validated, with numbers; unmet at 2026-12-03 12:00 is stated plainly.

Cut line, in order: (1) none of the undock step: it is mandatory (D-43), but its Nav2-free reverse can fall back to a fixed-distance reverse (Q-43); (2) nothing about the default: `opennav` is the default, a failure degrades as D-45 says; (3) staging by
Nav2 (`navigate_to_staging_pose: false`, robot placed in front of the pocket); (4) the real beacon and scene dock stay, because
nothing about docking can be validated without them. The contract, the stub and the conformance suite are never cut.

## Risks

| Risk | Mitigation |
|---|---|
| Unread `.cpp` behaviour of `SimpleChargingDock` (`isDocked`, `isCharging`, pose convention) does not fit the estimator | T1216 reads it by fake-world runs on both distros; fallback Q-39 (C++ plugin, two API builds) |
| The thin beam is never entered because the staging error is larger than 0.30 m | `no_beam_policy: prior` lets the server drive to the prior pose; staging distance and tolerances tuned in T1223 |
| Pocket inside the inflation: Nav2 cannot plan from the dock (measured, D-43), so undock is mandatory; the controller must back out of the 0.59 m pocket blind with about 0.11 m margin per side (Q-43, T1219); the controller's collision check rejects the approach | Q-34, Q-37; `use_collision_detection` false as a documented fallback |
| The remap of `myrobot_server` outputs does not take effect | T1211 reads it first; fallback is the owner's choice (Art. II item 3), never silent |
| Real-time factor 0.125: wall timeouts too short | R24 scaling; beacon staleness (Q-36) |
| `opennav_docking` not installed in the images | devops task T1225 first |
| Wheel gain 0.94 and 0.92 shifts the approach | closed loop; measured (Q-28) |
| Spec 011 not merged | the block lives in `vacuum_dock/config/dock.yaml` with the same keys (D-37) |
| Five days left, strategy unvalidated | `opennav` stays the default; if it cannot start or dock, D-45: bounded retries, `DOCK_FAILED`, the robot stays where it is (same practical outcome as today), and the report says not validated |
