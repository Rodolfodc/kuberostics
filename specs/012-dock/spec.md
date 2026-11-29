# 012: Dock (Nav2 `opennav_docking` as the default strategy, pluggable, simulated beacon, dock in the robot model)

Status: draft for review (revision 2, 2026-11-29: the owner chose `opennav_docking` as the default strategy) · Depends on:
001 (skeleton, mux, supervisor), 003 (map and `map -> my_robot_odom` TF, 003-R30), 005 (Nav2 chain, stuck and escape,
005-R30 dock request), 011 (robot profile; **not on `main`**, only on `origin/docs/spec-009b-and-agents`) · Used by: 009b
(CHARGED is the sync window), 006 (the dock job that sends `start`)

Numbering: spec 012 (009b, 009c and 011 exist only on `origin/docs/spec-009b-and-agents`). Decisions **D-37 to D-45**
(D-32 to D-36 are taken by proposals of 009b, 009c and 011 on that branch) and open questions **Q-27 to Q-45** (Q-25 and
Q-26 are the highest on that branch). Tasks are T12xx.

Position in the cut order (Art. IX.3): docking is **not** one of the six core modules and is not in the cut list, but it
is not on the critical path either. Today (2026-11-29) is five days before the 2026-12-04 deadline. **`opennav` is the
default strategy now** (owner decision Q-33, 2026-11-29: the legacy `ia368ii` path moves nothing, so it has no value as a
default); `ia368ii` stays selectable as `dock_strategy:=ia368ii` (the synthetic one, a regression baseline). Conformance and
the simulator docking runs are **acceptance measurements** reported in the delivery, not a gate for the default (D-45).

## Goal

The robot returns to a charging base in the House scene by calling a **standard docking action**, served by the stock
Nav2 `opennav_docking` server with a small adapter of ours, and the server is **replaceable by any node that serves the
same action** (owner decisions c and d). The spec fixes the contract of a dock strategy (action, lifecycle, mux input,
conformance tests), the default strategy (Nav2 `opennav_docking` plus one pose-estimator node that turns the course
beacon into a dock pose), the dock as part of the robot model (profile block, scene object), and the supervisor changes.

## Out of scope

- Changing the IA368II mode machine or its battery simulation (Art. II, D-08).
- The decision of *when* to dock (005-R30, IA368II low-battery rule 0.25) and of *when to leave* the dock (an external
  `start`, spec 006 or a person).
- Stuck detection and escape (spec 005; the dock reuses them through the supervisor, 001-R07).
- Writing our own approach controller, phase machine or C++ dock plugin: `opennav_docking` provides them (D-40). A C++
  plugin is a fallback only (Q-39).
- Real-robot docking: the beacon is simulated by a script in the scene (D-41).
- Deploying a third-party strategy to K3s: strategies move the robot and always run on it (Art. VI, VII).

## Facts this spec relies on

### Verified in throwaway containers, 2026-11-29

`docker run --rm osrf/ros:jazzy-desktop-full` and `ros:lyrical-ros-base`, `apt-get install ros-<distro>-opennav-docking
ros-<distro>-opennav-docking-core ros-<distro>-opennav-docking-bt ros-<distro>-nav2-lifecycle-manager`; headers read from
`/opt/ros/<distro>/include`, the node run under a `nav2_lifecycle_manager` named `lifecycle_manager_core`, parameters read
with `ros2 param get`, topics with `ros2 node info`. The `.cpp` sources are not installed, so **behaviour that is only in
the sources is marked unverified**. `rosdep resolve opennav_docking` gives `ros-jazzy-opennav-docking` and
`ros-lyrical-opennav-docking` (neither is installed in our images yet; rosdep installs it from a `package.xml`).

| Fact | Jazzy (1.3.14) | Lyrical (1.5.2) |
|---|---|---|
| Packages | `opennav_docking`, `opennav_docking_core` (plugin headers), `opennav_docking_bt` | same |
| Node and executable | node `docking_server`, `ros2 run opennav_docking opennav_docking`; a `nav2_util::LifecycleNode` | node `docking_server`; a `nav2::LifecycleNode` (`nav2_ros_common`) |
| Actions served | `/dock_robot` (`nav2_msgs/action/DockRobot`), `/undock_robot` (`UndockRobot`); both **remap** with `-r dock_robot:=/myRobot/dock` (goal accepted on the remapped name, both distros) | same |
| Action client | `/navigate_to_pose` (`NavigateToPose`) for the staging pose | same |
| Lifecycle under a manager | **active under a Nav2 `lifecycle_manager` named `lifecycle_manager_core` with `bond_timeout: 0.0`** (our manager's setting); log "Creating bond", no failure over the run | same |
| `cmd_vel` output | `/cmd_vel`, **`geometry_msgs/Twist`** by default | `/cmd_vel`, **`geometry_msgs/TwistStamped` by default**; with `enable_stamped_cmd_vel: false` it is `Twist` (verified); remapped to `/myRobot/mux/docking` in both |
| Odometry | no subscription | subscribes `/odom` (`nav_msgs/Odometry`, parameters `odom_topic` `odom`, `odom_duration` 0.3) |
| Other subscriptions | `/battery_state` (`BatteryState`), `/local_costmap/costmap_raw` and `costmap_raw_updates`, `/local_costmap/published_footprint`, `/tf`, `/tf_static` | same |
| Other publications | `/dock_pose`, `/filtered_dock_pose`, `/staging_pose` (`PoseStamped`), `/docking_trajectory` (`Path`) | same |
| Service | `/docking_server/reload_database` (`nav2_msgs/srv/ReloadDockDatabase`) | same |
| Dock database | parameters: `docks: [names]`, per dock `<name>.type` (a plugin name from `dock_plugins`), `<name>.frame`, `<name>.pose` `[x, y, yaw]`, `<name>.id`; or a file (`dock_database` YAML, `docks:` map with `type`, `frame`, `pose`, optional `id`, as in the shipped `dock_files/test_dock_file.yaml`) | same |
| Dock plugin interface (`opennav_docking_core::ChargingDock`) | `configure(parent, name, tf)` with `rclcpp_lifecycle::LifecycleNode::WeakPtr` and `std::shared_ptr<tf2_ros::Buffer>`; `cleanup`, `activate`, `deactivate`; `getStagingPose(pose, frame)`, `getRefinedPose(PoseStamped &, id)`, `isDocked`, `isCharging`, `disableCharging`, `hasStoppedCharging`, `isCharger`. **No** `startDetectionProcess`/`stopDetectionProcess` | the same with `nav2::LifecycleNode::WeakPtr` and `nav2::TransformBuffer::SharedPtr`; **adds** pure-virtual `startDetectionProcess()` and `stopDetectionProcess()`, `DockDirection` (`getDockDirection`), `shouldRotateToDock` |
| Plugins shipped | `simple_charging_dock`, `simple_non_charging_dock` (`plugins.xml`) | same plus a test plugin |
| `SimpleChargingDock` parameters (all declared, defaults read) | `charging_threshold` 0.5, `docking_threshold` 0.05, `staging_x_offset` -0.7, `staging_yaw_offset` 0.0, `filter_coef` 0.1, `use_battery_status` true, `use_external_detection_pose` false, `external_detection_timeout` 1.0, `external_detection_translation_x` -0.2, `external_detection_rotation_{roll,pitch,yaw}` -1.57, 1.57, 0.0, `use_stall_detection` false, `stall_*` | the same, plus `dock_direction` (`forward`), `rotate_to_dock` false, `detector_service_name` empty, `detector_service_timeout` 5.0, `subscribe_toggle` false |
| External detection | with `use_external_detection_pose: true` the plugin subscribes **`/detected_dock_pose`** (`geometry_msgs/PoseStamped`) (verified); no C++ is needed to feed it | same, and a `Trigger` service can switch the detector on and off (`detector_service_name`) |
| Server parameters | `fixed_frame` **`odom`**, `base_frame` `base_link`, `controller_frequency` 50.0, `initial_perception_timeout` 5.0, `wait_charge_timeout` 5.0, `dock_approach_timeout` 30.0, `dock_prestaging_tolerance` 0.5, `max_retries` 3, `undock_linear_tolerance` 0.05, `undock_angular_tolerance` 0.05, `dock_backwards` false, `navigator_bt_xml` empty, `action_server_result_timeout` 10.0 | the same, plus `rotate_to_dock_timeout` 10.0, `rotation_angular_tolerance` 0.05, `odom_topic`, `odom_duration`; **`dock_backwards` no longer exists** (it is the plugin's `dock_direction`); no `action_server_result_timeout` |
| Controller (graceful) | `controller.v_linear_max` 0.25, `v_linear_min` 0.1, `v_angular_max` 0.75, `slowdown_radius` 0.25, `k_phi` 3.0, `k_delta` 2.0, `beta` 0.4, `lambda` 2.0, `use_collision_detection` true, `costmap_topic` `local_costmap/costmap_raw`, `footprint_topic` `local_costmap/published_footprint`, `dock_collision_threshold` 0.3, `projection_time` 5.0 | the same, plus `controller.deceleration_max` 2.5 |
| `DockRobot` goal | `bool use_dock_id` (true), `string dock_id`, `PoseStamped dock_pose`, `string dock_type`, `float32 max_staging_time` (1000.0), `bool navigate_to_staging_pose` (true) | identical |
| `DockRobot` result | `bool success`, `uint16 error_code`, `uint16 num_retries`, `string error_msg`; codes NONE 0, DOCK_NOT_IN_DB 901, DOCK_NOT_VALID 902, FAILED_TO_STAGE 903, FAILED_TO_DETECT_DOCK 904, FAILED_TO_CONTROL 905, FAILED_TO_CHARGE 906, UNKNOWN 999 | the same **plus** GOAL_REJECTED 1, SEND_GOAL_FAILURE 2, TIMEOUT 907; it fills `error_msg` (Jazzy returned it empty for the same failure, error 999) |
| `DockRobot` feedback | `uint16 state` (NONE 0, NAV_TO_STAGING_POSE 1, INITIAL_PERCEPTION 2, CONTROLLING 3, WAIT_FOR_CHARGE 4, RETRY 5), `Duration docking_time`, `uint16 num_retries` | identical |
| `UndockRobot` goal / result | `string dock_type`, `float32 max_undocking_time` (30.0); result `success`, `error_code` (NONE 0, DOCK_NOT_VALID 902, FAILED_TO_CONTROL 905, UNKNOWN 999), `error_msg`; no feedback | the same plus GOAL_REJECTED, SEND_GOAL_FAILURE, TIMEOUT 907 |
| First call without TF | goal accepted, aborted, `error_code` 999 (log: `"map" ... does not exist`) | the same, with the message in `error_msg` |

**Unverified** (only in the `.cpp` sources, not installed): how `isDocked()` of `SimpleChargingDock` decides (the
parameter `docking_threshold` 0.05 and `use_stall_detection` suggest: distance from the base to the dock pose, or stall);
how `isCharging()` decides (`use_battery_status` and `charging_threshold` suggest: `BatteryState` status or current); the
orientation convention of the dock pose yaw and the sign of `staging_x_offset` for a forward dock (the upstream README
says negative is behind the dock pose; not read here); whether `use_external_detection_pose` makes `getRefinedPose` fail
when no message is newer than `external_detection_timeout`; the exact feedback rate outside CONTROLLING. T1216 checks each
on both distros.

### From the repository and the owner's measurements

| Fact | Source |
|---|---|
| `behaviour_server` goes AUTODOCKING to CHARGING when `/myRobot/charging_base/strengthSignal` is above **0.8**, and keeps the **last** value received. | `behaviour_server.py` lines 139-141, 169-170 |
| `myrobot_server` publishes both charging-base topics at 5 Hz with **random** values (in AUTODOCKING, CHARGING, CHARGED strength 1.0 with 30 % chance per tick) and simulates the battery: drains 0.002 per tick in CLEANING, charges 0.004 per tick in CHARGING; `BatteryState.power_supply_status` is CHARGING **only** in mode CHARGING and DISCHARGING otherwise. | `myrobot_server.py` lines 134-165 |
| The IA368II `autodocking_server` is a placeholder (`angular.z = -0.5 * relativeAngle`, `linear.x = 0.1 + 0.2 * strength`, only in AUTODOCKING). | `autodocking_server.py` lines 111-118 |
| `stop` in CLEANING gives AUTODOCKING and sets a latch; `start` forces CLEANING from any mode; CHARGING ends in CHARGED when the latch is set (battery 0.999). | `behaviour_server.py` lines 144-174; spec 005 Q-12 |
| Dock placement (owner-confirmed, sim-operator, PR #84, `tools/sim_bench/DOCK_SCENE_FACTS.md`; this spec has not read that file and uses the figures the owner gave): `/chargingBase` at world (4.100, 5.386, 0.050), yaw -180 deg, beam axis world -y; robot docked front-first at (4.100, 5.216, 0.080), yaw 0, docking sensor 0.080 m from the beam origin; bare wall pocket 0.59 m wide at the east end of the kitchen north wall (cabinet end x 3.80, partition x 4.40 to 4.50); beam clear 2.0 m; the robot starts docked. | owner message 2026-11-29 |
| Course beacon: `strength = 1 - d / 2 m`; `relativeAngle` positive = dock on the left; Charging flag at d <= 0.10 m checked once per second; beam 5 cm wide at the sensor, 50 cm at 2 m (+-7 degrees), 5 cm tall. Our `models/myRobot.ttm` has **no beacon or sensor script**; battery decay 0; the Kinect sits 1 cm in front of the docking sensor inside the beam (resolved by the beacon rule of 012-R35, no model change); the dock and cabinets are **not respondable**; IA368II has no `charging_base_node`. | owner message; course work `temp/docs/autodocking.md` |
| Wheel gain of `vacuum_sim_bridge`: 0.94 linear, 0.92 angular. Real-time factor about 0.125. | owner message |
| Nav2: `robot_radius` 0.18, `inflation_radius` 0.35, `cost_scaling_factor` 3.0; the pocket centre is 0.295 m from each wall (about 0.11 m margin per side, wholly inside the inflation). | owner message |
| Course robot: rear bumper only; front blind zone below 0.10 m. | `temp/CLAUDE.md` fact 1 |
| `mux/docking` priority 40, `mux/nav` 60, `mux/escape` 80; `stuck_detector` counts motion at `abs(v) >= 0.05` or `abs(w) >= 0.20` over 3 s. | `docs/lifecycle-managers.md`; `topics.yaml` |
| `skeleton.launch.py` starts each IA368II node by itself with a per-executable remap dict (`IA368II_REMAPS`). | `src/vacuum_bringup/launch/skeleton.launch.py` lines 40-44, 70-76 |

## Decisions of this spec

| ID | Status | Decision | Rationale |
|---|---|---|---|
| D-37 | Proposed (owner decision a, 2026-11-29) | The dock is part of the **robot model**: the profile of spec 011 gets a `dock` block (pose, beam geometry, staging distance, contact distance, scene object). One pure helper reads it; the scene setup script, the beacon bridge, the pose estimator and the generated `opennav_docking` dock database all consume the same numbers. Needs an **amendment of 011-R02 and D-36** ("no other key" becomes "and the `dock.*` keys"). Fallback if 011 is not merged: the same keys in `vacuum_dock/config/dock.yaml`. | A second robot model has another dock; one source of truth keeps the scene, the bridge and the server from drifting. |
| D-38 | Proposed | **The dock strategy contract is a standard Nav2 action pair**, not an interface of our own: `/myRobot/dock` (`nav2_msgs/action/DockRobot`) and `/myRobot/undock` (`nav2_msgs/action/UndockRobot`), served by a `LifecycleNode` named `docking_server` that publishes unstamped `Twist` only on `/myRobot/mux/docking`. The supervisor calls the action **directly**; **no wrapper node** and no `vacuum_interfaces` action are needed. Any node that serves the pair with the `DockRobot` semantics passes the conformance suite and can replace the default. Strategies are selected by name with `dock_strategy:=<name>` and made plug and play by D-44 (default `opennav`, D-45; Art. III.5, IV.2). | The owner asked for pluggability and for opennav; opennav already serves this pair, with error codes, retries and a feedback state. A wrapper would only translate between two near-identical interfaces. The cost is that a third-party interface becomes our contract: it is pinned by the Nav2 package versions on both distros (1.3.14 and 1.5.2, wire-compatible for the fields we use, see "API differences"). |
| D-39 | Proposed | **Who declares arrival.** IA368II declares it for the *mode*: AUTODOCKING to CHARGING at strength > 0.8 (about 0.4 m from the dock), and CHARGING to CHARGED at battery 0.999 once the stop latch is set. The supervisor **never ends AUTODOCKING** and **never cancels the dock goal for those flips**; it keeps the `DOCKING` submode until the `DockRobot` result. The strategy declares arrival for the *robot* (`success = true`). The goal must survive CHARGED: charging is 0.02 per wall second, so from 0.8 the mode is CHARGED about 10 s after the flip, while the last 0.3 m at 0.1 m/s or less takes 3 s of simulated time, 24 s of wall time at 0.125x. This **amends D-05, 001-R21 and the 001 plan row "mode not in {CLEANING, AUTODOCKING}: cancels ongoing actions"** (amendment A3). `opennav_docking` does not read the mode, so *cancel on mode change* is the supervisor's job (012-R52). | `behaviour_server.py:141` flips early; with the mode as the only arrival signal a strategy could not report a failed approach. |
| D-40 | Proposed (owner decision, 2026-11-29: use `opennav_docking`) | The default strategy `opennav` is the **stock** `opennav_docking` server with the **stock** `SimpleChargingDock` plugin configured with `use_external_detection_pose: true`, plus **one node of ours**, `dock_pose_estimator`, that turns the beacon into a `PoseStamped` on `/myRobot/dock/detected_pose` (remapped from `/detected_dock_pose`). **No C++ plugin, no approach controller, no phase machine.** The server uses `NavigateToPose` for the staging pose (our Nav2, `nav:=true`) and its own graceful controller for the final approach. | A beacon does not fit the pose-based plugin interface directly (next section); the stock plugin already accepts an external pose, so the adapter is a small Python node instead of two C++ builds against two Nav2 APIs. |
| D-41 | Proposed (owner decision b; remaps are Art. II adaptation 2) | The beacon is **real in the simulator**: a script on the dock object answers with the course formula, and a new `vacuum_sim_bridge` node `my_robot_charging_base_node` publishes `/myRobot/charging_base/strengthSignal` and `relativeAngle` **continuously** (10 Hz) with **0.0 meaning "no beam"**. The launch remaps the two charging-base outputs of `myrobot_server` to sinks (`/myRobot/legacy/strengthSignal`, `/myRobot/legacy/relativeAngle`) when `beacon:=sim`, node-scoped, and the `autodocking_server` output to `/myRobot/legacy/docking_cmd_vel` when `dock_strategy` is not `ia368ii` (as D-04 does for `cleaning_server`). The battery stays simulated by IA368II (D-08). `my_robot_charging_base_node` is one more plain node under the **D-26 exception that D-27 proposes and the owner has not yet decided**. | Two publishers on the frozen topics would mix the random fake with the real beam. Publishing only inside the beam would leave `behaviour_server._near_base` True after a dock, so the next AUTODOCKING would flip to CHARGING at once. |
| D-43 | Decided by the owner (option A, 2026-11-29; measured by the sim-operator, `tools/sim_bench/BATTERY_50_RUN.md` on `origin/chore/dock-scene-inspection`: coverage failed 22 s after start) | **Coverage never plans from the docked pose.** The robot starts docked and the pocket centre puts the docked robot 0.17 to 0.19 m from the wall, inside the Nav2 `robot_radius` 0.18 and `inflation_radius` 0.35, so the global planner cannot plan from there. Every cycle therefore starts with `UndockRobot` (the stock server backs out a fixed distance to the staging pose **without the global planner**) and only then `CoverRoom`: the supervisor sequence on a `start` from CHARGED, CHARGING or AUTODOCKING while docked is undock, then cover. The same applies after a charge, when the robot leaves CHARGED. Undocking is mandatory, no longer optional (`undock_on_start` is removed; 012-R58 and R59). If undock fails, the robot stays docked and notifies; it never plans from the dock. | The measured failure; the planner is the wrong tool inside the pocket, the dock controller is the right one. The dock is not moved (owner: the backing-out is a validation task, not a reason to relocate). |
| D-42 | Decided by the owner (Q-40 = A, 2026-11-29; replaces the `dock_server` wrapper of revision 1) | `docking_server` is a **Nav2 node**: it lives in `lifecycle_manager_nav`, not in `lifecycle_manager_core`. It was verified to run under a manager named `lifecycle_manager_core` with `bond_timeout: 0.0`, so either works; nav is recommended because the server needs `NavigateToPose` and the local costmap topics, and a Nav2 failure already stops automatic motion (005-R36). `dock_pose_estimator` is ours and lives in `lifecycle_manager_core`. | Same family as `controller_server`; the core manager keeps the nodes that work without Nav2 (stop guard, supervisor, stubs). The owner may prefer core (Q-40). |
| D-44 | Proposed (owner design requirement, 2026-11-29: as plug and play as possible) | A dock strategy is a **self-contained package** that declares itself in one small manifest, `dock_strategy.yaml`, installed in its share directory and registered in the ament index under the resource type `vacuum_dock_strategies`. The manifest says which nodes the strategy runs, which lifecycle manager owns them (`nav`, `core` or `own`), what it requires, which parameter files and timeouts it has, and which private topics it uses. Selecting it is **one launch argument**, `dock_strategy:=<name>`; no edit of our launch files, the supervisor, the mux configuration or `topics.yaml` is needed. Discovery, the error for an unknown name and the argument style copy the robot descriptor of spec 011 (`robot:=<name>`: `available_*()`, `*Error` listing the available names, `resolve_*()`, optional `*_params_file` override). A single command, `ros2 run vacuum_dock dock_strategy_check <name>`, runs the conformance suite against any installed strategy. The built-in `ia368ii` (legacy) strategy is itself a manifest with no nodes. The host, not the strategy, publishes the common telemetry (`dock_monitor`, 012-R72). | One mechanism for the legacy path, the default and a third-party strategy; the owner can swap the dock node by installing a package and changing one argument. |
| D-45 | Decided by the owner (Q-33 = `opennav` is the default now; Q-42 = A, 2026-11-29) | `skeleton.launch.py`, `dock.launch.py` and the supervisor default to `dock_strategy:=opennav` and `beacon:=sim` (`dock_goal_enabled` true); `ia368ii` stays selectable (`dock_strategy:=ia368ii`, `beacon:=ia368ii`) as the synthetic baseline. The 5-of-5 dockings from 3 start poses and the conformance runs on both distros are **acceptance measurements** recorded in the delivery (`validated` or `not validated`, with the numbers), not a gate. **Reporting rule:** if by 2026-12-03 12:00 they are not met, the delivery states so plainly, with what was measured. **No beam:** the dock approach uses the profile dock pose as the prior; the beam only refines when the robot is inside the wedge; there is no silent error-904 failure by default, only failure after bounded retries with `DOCK_FAILED` / `UNDOCK_FAILED`. **If the strategy cannot start:** (a) at launch, a missing package or an invalid manifest of the **implicit** default makes the launch log an ERROR and fall back to `ia368ii` (the robot must still run, Art. IV); an explicitly named strategy fails the launch with the list of names; (b) at run time, when the action server is absent or its manager failed, the supervisor waits `dock_server_wait_s` (10 s, times `sim_slowdown`), counts a failed attempt, retries up to `dock_max_attempts`, publishes ERROR `DOCK_FAILED` and the robot **stays where it is** with the orchestrator mode untouched (AUTODOCKING). That is the same practical outcome as today (the robot does not reach the dock; today the IA368II placeholder drives on a random signal and does not dock either), except that it stands still and says so. | The owner rejected a default that moves nothing; Art. VI.3 keeps every failure bounded and notified. |

Constitution: **no amendment is needed.** Art. II adaptations 1 and 2 (submode, launch remap) are used; Art. III.2, III.3 and
III.5 hold; Art. VI.1 holds. Art. X.4: if Q-39 ever forces a C++ plugin, its distro-specific code needs the justification
of the API differences recorded here.

## Does a beacon fit the plugin interface?

**Not directly.** `ChargingDock` is pose-based: `getRefinedPose(PoseStamped &, id)` returns a dock **pose** (position and
yaw), `getStagingPose` derives the staging pose from a dock pose, and `isDocked` is checked against it. The course beacon
gives only a **range** (`d = 2 * (1 - strength)`) and a **bearing** (`relativeAngle`) of the beam origin, **and only inside
a +-7 degree wedge**. It has no orientation, and it is silent (0.0) outside the wedge. So a node must turn it into a pose:

- **Position** in the map: robot pose (TF `map -> base_link`) plus the docking-sensor offset, plus the polar offset
  `d * (cos(angle), sin(angle))` in the sensor frame; shifted by the fixed vector from the beam origin to the docked base
  pose of the profile, so that the published pose is the pose the base must reach (what `docking_threshold` is compared to,
  unverified).
- **Orientation:** not observable from one reading; it is taken from the profile (the dock yaw is a fact of the scene,
  012-R32).
- **No beam:** the estimator publishes the **prior** (the profile pose) or stays silent (`no_beam_policy: prior | silent`,
  default `prior`, Q-42 resolved by D-45). With `prior` the thin wedge cannot starve the plugin's `external_detection_timeout` (1.0 s): Nav2
  reaches the staging pose with a tolerance larger than the wedge (0.30 m wide at 1.17 m), and the beam then *corrects* the
  prior (the world-to-map offset of Q-29 and any scene error) instead of being the only source.
- **Honest limit:** the beacon therefore does not *find* the dock; the map and the profile do. It refines the position and
  confirms contact (`d <= 0.10 m`). A beam that is never seen still ends at the prior pose, and a wrong prior ends in a
  stall or `FAILED_TO_CHARGE`, handled by the supervisor's retry. `no_beam_policy: silent` (error 904) stays available as a non-default option for tests and strategies.

## The dock strategy contract

| Item | Contract |
|---|---|
| Node | `LifecycleNode` named `docking_server`, activated by a Nav2 lifecycle manager with `bond_timeout: 0.0` |
| Actions | `/myRobot/dock` (`DockRobot`), `/myRobot/undock` (`UndockRobot`) |
| Motion output | unstamped `geometry_msgs/Twist` on `/myRobot/mux/docking` only (priority 40); `max_publishers` 1; for strategies that stage with Nav2, the Nav2 phase moves the robot only through `NavigateToPose` on `/navigate_to_pose` |
| Inputs a strategy may use | `/myRobot/charging_base/strengthSignal`, `relativeAngle`, `/myRobot/dock/detected_pose`, `/myRobot/battery_state`, TF, odometry; names are parameters (D-07) |
| Result semantics | `success = true` only when the robot reached the dock by the strategy's own criterion; the error codes of `DockRobot` |
| Selection | launch argument `dock_strategy` (012-R20) |

The default strategy is configured by `vacuum_dock/config/opennav_docking.yaml` (the generated parts come from the profile):

```yaml
docking_server:
  ros__parameters:
    enable_stamped_cmd_vel: false          # D-13: Lyrical defaults to true (verified), Jazzy to false
    odom_topic: /myrobot/odom              # Lyrical only; Jazzy ignores it (D-07)
    fixed_frame: my_robot_odom             # the default is "odom" on both
    base_frame: base_link
    dock_plugins: [simple_charging_dock]
    simple_charging_dock:
      plugin: opennav_docking::SimpleChargingDock
      use_external_detection_pose: true
      external_detection_rotation_roll: 0.0    # defaults are -1.57, 1.57 (camera-style frames)
      external_detection_rotation_pitch: 0.0
      external_detection_rotation_yaw: 0.0
      external_detection_translation_x: 0.0    # default -0.2
      use_battery_status: true             # see 012-R16
      staging_x_offset: -1.0               # generated from dock.staging_distance_m
    docks: [home_dock]
    home_dock: {type: simple_charging_dock, frame: map, pose: [0.0, 0.0, 0.0]}   # generated from the profile (map frame, derived from the start pose; values to verify, Q-29)
    max_retries: 1                         # the supervisor adds its own bounded attempts (012-R53)
# remaps: cmd_vel -> /myRobot/mux/docking, dock_robot -> /myRobot/dock, undock_robot -> /myRobot/undock,
#         battery_state -> /myRobot/battery_state, detected_dock_pose -> /myRobot/dock/detected_pose
```

The dock pose convention (position of the docked base, yaw = direction of travel into the dock) and the sign of
`staging_x_offset` are assumptions to verify (listed as unverified above, T1216).

## API differences between the two versions (verified above; they affect configuration, not our code)

1. `cmd_vel` type default: Twist on Jazzy, TwistStamped on Lyrical: set `enable_stamped_cmd_vel: false` (D-13).
2. Lyrical subscribes odometry (`odom_topic`); Jazzy does not.
3. `dock_backwards` (server, Jazzy) is `dock_direction` (plugin, Lyrical); we dock forward, the default on both.
4. Lyrical adds `rotate_to_dock`, `rotate_to_dock_timeout`, `rotation_angular_tolerance`, the detector `Trigger` service and
   `controller.deceleration_max`; none is needed.
5. Action constants: Lyrical adds `GOAL_REJECTED`, `SEND_GOAL_FAILURE`, `TIMEOUT` (907) to both results and fills
   `error_msg`; the fields are identical. Our code must accept unknown error codes.
6. A C++ plugin would need two builds (`nav2_util`/`rclcpp_lifecycle` types on Jazzy; `nav2_ros_common` types and two extra
   pure-virtual methods on Lyrical): the reason for D-40.

## Robot profile `dock` block (D-37)

Added to `vacuum_sim_bridge/config/robots/<name>.yaml` (spec 011), same `/**` `ros__parameters` block, **dotted keys**.

| Key | Type | Default (myrobot) | Meaning | Consumers |
|---|---|---|---|---|
| `dock.frame_id` | string | `map` | **Q-29 = A (owner):** every dock pose in the block is expressed in the `map` frame. `map -> my_robot_odom` is a static identity transform from the recorded start pose (003-R30) and the robot starts docked, so the dock sits at the map origin region: the values below are **derived from the measured start pose and its measured yaw** by a pure helper `world_to_map(world_pose, start_pose)`, not typed by hand | all |
| `dock.x`, `dock.y` | double | derived (map) | beam origin in `map`: the world beam origin (4.100, 5.386) converted with the recorded start pose; the docked base is at the map origin by construction | scene script, estimator |
| `dock.yaw` | double | derived (map) | direction the beam points, out of the dock, in `map` (world -y, i.e. the docked base heading plus pi) | all |
| `dock.beam_half_angle_deg`, `dock.beam_range_m` | double | 7.0, 2.0 | wedge; `strength = 1 - d / beam_range_m` | scene script, estimator |
| `dock.contact_distance_m` | double | 0.10 | the course Charging distance; docked, the sensor is 0.080 m from the beam origin (strength 0.96) | estimator, scene script |
| `dock.docked_base_x`, `dock.docked_base_y`, `dock.docked_base_yaw` | double | derived (map): about (0, 0, 0) if the map axes follow the start pose; **verify** | the base pose when docked, in `map`; becomes the `opennav_docking` dock pose; its yaw is the direction of travel into the dock | database generation, estimator |
| `dock.world_x`, `dock.world_y`, `dock.world_yaw` | double | 4.100, 5.386, -pi (object yaw -180 deg) | **documentation of the scene only**, in the CoppeliaSim world frame (docked robot (4.100, 5.216) facing +pi/2); consumed by the scene setup script and the world-to-map conversion, never by the dock server or the estimator | scene setup script |
| `dock.staging_distance_m` | double | 1.0 | staging pose: this far from the docked base pose along its axis, facing the dock (1.17 m from the beam origin, 0.30 m wide wedge); becomes `staging_x_offset = -staging_distance_m` | database generation |
| `dock.undock_distance_m` | double | 1.0 | backing-out distance, equal to `staging_distance_m` (D-43, 012-R62) | database generation |
| `dock.pocket_width_m` | double | 0.59 | pocket width between the cabinet end (x 3.80) and the partition (x 4.40), margin about 0.11 m per side | site check |
| `dock.arrival_radius_m` | double | 0.15 | staging tolerance used in the conformance tests | tests |
| `dock.sensor_forward_m` | double | 0.09 | docking sensor ahead of the base origin along the heading (derived: 0.170 - 0.080; **to confirm** that the measured "robot at" is the TF base origin, Q-41) | estimator |
| `dock.scene_path` | string | `/chargingBase` | dock object in the scene copy | setup script |
| `dock.sensor_path` | string | `/myRobot/dockingSensor` | object whose pose measures the beam | scene script |
| `dock.strength_signal`, `dock.angle_signal` | string | `StrengthSignal`, `RelativeAngle` | suffixes of the float signals `<h><suffix>`; **names to read from `DOCK_SCENE_FACTS.md`** | script, bridge |
| `dock.rate_hz` | double | 10.0 | beacon bridge rate | bridge |

Pure helper `robot_profile.dock_block()` returns a `DockProfile` with `database_entry()` (type, frame, pose),
`staging_offset()` and `contact_strength()` (`1 - contact_distance_m / beam_range_m` = 0.95; docked strength 0.96, margin
0.01, Q-31). The launch writes the `opennav_docking` dock database from it and hands the block to `dock_pose_estimator`
explicitly (as for `robot_radius_m`, D-36).

## Requirements (EARS)

### Strategy contract (any `docking_server`)

| ID | Requirement | Verification |
|---|---|---|
| 012-R01 | The dock strategy shall run as a `LifecycleNode` named `docking_server`, activated by a Nav2 `lifecycle_manager` with `bond_timeout: 0.0` (in `lifecycle_manager_nav` for `opennav`, D-42), and shall serve `/myRobot/dock` (`DockRobot`) and `/myRobot/undock` (`UndockRobot`). | conformance C01, C02 |
| 012-R02 | While not active the node shall reject goals; while a goal runs it shall not run a second one in parallel (a preempting goal replaces it, as the Nav2 `SimpleActionServer` does). | conformance C03 |
| 012-R03 | The node shall publish `Twist` (unstamped) only on `/myRobot/mux/docking`, never on `/myRobot/cmd_vel` or another mux input; its Nav2 phase moves the robot only through `NavigateToPose`. | conformance C04 |
| 012-R04 | When no goal is active, and from `silence_s` (0.5 s) after a goal ends, is cancelled or the node is deactivated, the node shall publish no `Twist` or a zero `Twist`. | conformance C05 |
| 012-R05 | When a goal is cancelled or the node is deactivated during the staging phase, the node shall cancel its own `NavigateToPose` goal within `nav_cancel_s` (1.0 s). | conformance C06 |
| 012-R06 | The staging navigation and the final approach shall not run at the same time (`mux/nav` has priority 60 and would override `mux/docking`, 40). | conformance C07 |
| 012-R07 | The feedback `state` shall be in the set of `DockRobot.Feedback` and be published at 1 Hz or faster while the state is CONTROLLING. | conformance C08 |
| 012-R08 | A DOCK goal shall end within its own bounds (`max_staging_time`, `dock_approach_timeout`, `initial_perception_timeout`, `wait_charge_timeout`) with an error code, never run unbounded (Art. VI.3). | conformance C09 |
| 012-R09 | A DOCK goal shall end with `success = true` only when the robot reached the dock by the strategy's own criterion; it shall **not** succeed because the orchestrator mode or the `BatteryState` status changed (IA368II flips both at 0.4 m, D-39). | conformance C10 |
| 012-R10 | When no beam and no prior are available the goal shall end with `FAILED_TO_DETECT_DOCK` (904) within the perception timeout. | conformance C11 |
| 012-R11 | The node shall limit its commands to `max_linear_m_s` and `max_angular_rad_s` (0.25 m/s and 0.75 rad/s for `opennav`; always within the bridge caps 0.5 and 1.57). | conformance C12 |
| 012-R12 | An UNDOCK goal started at the docked pose shall drive the robot back to the staging pose within `max_undocking_time` and end with `success = true`; the final speed is zero. | conformance C13 |
| 012-R13 | Configure, activate, deactivate and cleanup shall be repeatable (three cycles). | conformance C01 |
| 012-R14 | The strategy shall not own policy: it does not request AUTODOCKING and does not publish the mode or the stop lock. | conformance C14 |
| 012-R15 | The conformance suite shall pass for `example` (the stub) and for `opennav` on Jazzy and Lyrical; a third-party strategy passes the same suite before it is selected (Art. IV.2). | CI + local |
| 012-R16 | With `use_battery_status: true` the plugin reads `/myRobot/battery_state`; because IA368II reports CHARGING from the early flip, charging looks true about 0.4 m before contact. This is accepted for the charge confirmation (it is the IA368II charging, D-08) and shall not be the arrival criterion (012-R09). | conformance C10 |

### Selection and launch

| ID | Requirement | Verification |
|---|---|---|
| 012-R20 | `skeleton.launch.py` and `vacuum_dock/launch/dock.launch.py` shall accept `dock_strategy:=<name>` (D-38, D-44; **default `opennav`**, D-45), `beacon:=sim` or `beacon:=ia368ii` (**default `sim`**) and `dock_params_file` (default empty = the strategy's own files; non-empty replaces them). The name resolves through the strategy manifests found in the ament index (012-R70). An explicitly named unknown strategy fails the launch at startup with the list of available names; an unresolvable **implicit** default (package missing, invalid manifest) logs an ERROR and starts `ia368ii` with `beacon:=ia368ii` instead (D-45). | launch_testing |
| 012-R21 | With `ia368ii` (a manifest with no nodes) the launch starts no `docking_server`, keeps D-05, and the supervisor `dock_goal_enabled` is false. With any other strategy the launch starts the nodes of its manifest, remaps the `autodocking_server` output to `/myRobot/legacy/docking_cmd_vel` and sets `dock_goal_enabled` true. Exactly one node publishes on `mux/docking` in each case. | contract (live graph) |
| 012-R22 | With `beacon:=sim` the launch shall start `my_robot_charging_base_node` and add to the `myrobot` entry of `IA368II_REMAPS` the remaps of its `strengthSignal` and `relativeAngle` outputs to the legacy sinks, **node-scoped** (`behaviour_server` must keep reading the real topics). `dock_strategy:=opennav` shall refuse `beacon:=ia368ii`. | launch_testing + contract |
| 012-R23 | The nodes of a strategy shall be added to the node list of the manager its manifest names (`nav`: `lifecycle_manager_nav`; `core`: `lifecycle_manager_core`; `own`: a manager the strategy declares), by the launch at startup, never by editing `lifecycle_*.yaml`; the host nodes `dock_pose_estimator` (opennav only) and `dock_monitor` are in `lifecycle_manager_core`. Every node is in `node_classification.yaml` with its reason (D-26). | config test |
| 012-R24 | `sim_slowdown` shall scale the wall-clock bounds of the server (`dock_approach_timeout`, `initial_perception_timeout`, `wait_charge_timeout`, `rotate_to_dock_timeout`, goal `max_staging_time`), through the params-file rewrite already used for Nav2, and not `silence_s` or the estimator timeouts. At the measured 0.125x the 30 s approach bound becomes 240 s. | config test |
| 012-R25 | The launch shall write the dock database and `staging_x_offset` from the profile (pure helper, no hand-copied numbers) and set `enable_stamped_cmd_vel`, `odom_topic` and `fixed_frame` explicitly (Art. X.3). | unit + launch test |
| 012-R26 | `vacuum_dock` shall bring up alone (Art. III.1): `dock.launch.py` starts the strategy with a fake beacon and mux, without the simulator. | launch_testing |
| 012-R70 | `vacuum_dock` shall provide `available_strategies()`, `resolve_strategy(name)` and `StrategyError` (pure), reading the manifests registered in the ament index resource type `vacuum_dock_strategies`; `StrategyError` shall name the available strategies and, for an invalid manifest, the file and the field; the manifest schema is the one in "Plug and play" and is validated at startup. | unit |
| 012-R71 | Selecting a strategy shall need **only** `dock_strategy:=<name>` (and, optionally, `dock_params_file`): installing the package and setting the argument shall start its nodes under the manager of its manifest with the remaps, the `dock.*` block (when `receives_profile`), the `sim_slowdown` scaling of its `timeout_params` and the profile adapter, without editing our launch files, the supervisor, the mux configuration or `topics.yaml`. | launch_testing with the example package |
| 012-R72 | The host node `dock_monitor` (`lifecycle_manager_core`) shall observe the action interface (`/myRobot/dock/_action/status` and `feedback`, `/myRobot/undock/_action/status`) and publish the common telemetry `/myRobot/telemetry/docking_server` at 1 Hz with the keys `active`, `state`, `goals_total`, `goals_succeeded`, `goals_failed`, `last_error_code`, `last_error_msg`, `strategy`, so that no strategy has to publish telemetry itself (D-20). | unit + node |
| 012-R73 | `ros2 run vacuum_dock dock_strategy_check <name>` shall run the conformance suite against the named strategy with the fake world and exit non-zero on any failure (section "The acceptance command"). | launch_testing |
| 012-R74 | The package `vacuum_dock_example` shall be a complete strategy that passes `dock_strategy_check` on both distros and serves as the worked example and the stub (Art. IV). | CI matrix |
| 012-R75 | A strategy that requires Nav2 shall declare `requires: {nav: true}` and the host shall refuse to start it with `nav:=false`, with a message naming the strategy. | launch_testing |

### Pose estimator (`dock_pose_estimator`, ours)

| ID | Requirement | Verification |
|---|---|---|
| 012-R30 | The node shall publish `PoseStamped` on `/myRobot/dock/detected_pose` at `rate_hz` (10 Hz): with a valid beam (`strength > 0.0` and younger than `signal_timeout_s`, 0.6 s) the pose computed from range, bearing, TF and the profile offsets; without a beam, per `no_beam_policy`. | unit (pure core) + node |
| 012-R31 | `BeaconPoseEstimator` (pure, no ROS) shall compute `d = beam_range_m * (1 - strength)`, the beam origin in the map and the docked base pose from the fixed profile vector and the prior yaw; it shall reject `strength` outside (0, 1] and angles outside [-pi, pi]. | unit |
| 012-R32 | The yaw of the published pose shall be the profile `dock.docked_base_yaw`; the estimator shall never publish a yaw derived from the bearing. | unit |
| 012-R33 | The node shall log every beam found or lost and publish telemetry at 1 Hz on `/myRobot/telemetry/dock_pose_estimator` (keys `beam`, `strength`, `angle`, `published`, `no_beam_policy`) (D-20). | node |

### Beacon (simulated, D-41)

| ID | Requirement | Verification |
|---|---|---|
| 012-R34 | `my_robot_charging_base_node` shall read the float signals `<h>StrengthSignal` and `<h>RelativeAngle` and publish `std_msgs/Float32` on `/myRobot/charging_base/strengthSignal` and `relativeAngle` at `dock.rate_hz`, **continuously**; outside the beam or with a missing signal both are 0.0. | unit (fake `SimClient`) |
| 012-R35 | **Beacon rule (resolves Q-38).** The scene dock script shall write `<h>StrengthSignal` and `<h>RelativeAngle` when the beam hits **any object of the `/myRobot` tree** (not only `/myRobot/dockingSensor`), so the Kinect, which sits 1 cm in front of the docking sensor, does not occlude it; the model `models/myRobot.ttm` is not changed. The strength is computed from poses to the docking sensor front face, `clamp(1 - (d - 0.005) / beam_range_m, 0, 1)` (the same numbers as before), and `relativeAngle` is the bearing of the beam origin in the sensor frame (+x forward, **positive = dock on the left**, in (-pi, pi]). The script shall also write the Charging flag, observed live (1 at t = 1.00 s, per the owner's measurement). Wedge note: the 28 cm wide Kinect makes the robot visible slightly outside the +-7 degree wedge (lateral 0.20 m at d = 1.0 m gives strength 0.493 and angle 0.197); consumers shall not assume the strength is zero beyond 7 degrees. The sign is tested at the bridge and stated in `interfaces.md`. | sim (local) + unit |

### Scene dock (D-37, D-41)

| ID | Requirement | Verification |
|---|---|---|
| 012-R40 | `tools/sim_bench/dock_scene_setup.py` shall prepare the dock in the **running working copy** of the scene (`.sim/scene-<port>.ttt`, never `scene_house.ttt`): verify that `dock.scene_path` exists at the profile pose (create a box there only if it is missing), install the beacon script as a child simulation script, apply the beacon rule of 012-R35, save `.sim/house_dock.ttt`; idempotent. `SCENE_SRC=.sim/house_dock.ttt tools/sim.sh start` loads it. | sim (local), report |
| 012-R41 | A pure helper `check_dock_site(grid, dock, robot_radius_m)` shall verify on a saved map that the staging pose and the corridor from it to the docked base pose (width `2 * robot_radius_m`) are free and the dock is on an occupied or border cell. | unit |
| 012-R42 | The setup shall print and save the YAML `dock` block it used and the world-to-map conversion, so profile and scene cannot disagree. | sim (local) |

### Supervisor (amendment A3 to 001 and 005; `vacuum_supervisor`)

| ID | Requirement | Verification |
|---|---|---|
| 012-R50 | Where `dock_goal_enabled` is true, **while** the mode is AUTODOCKING, the submode is NONE, the stop lock is off, no goal runs and the attempts of this episode are not exhausted (R53), the supervisor shall publish the `DOCKING` submode within 0.5 s and send a `DockRobot` goal (`use_dock_id: true`, `dock_id` from its parameter, `navigate_to_staging_pose: true`) on `/myRobot/dock`; a `cover_room` goal is cancelled first (001-R21). Level-triggered: it also covers an escape that began in CLEANING and ends after the mode became AUTODOCKING (resume `DOCKING`), a lock reset in AUTODOCKING, and a supervisor activated while the mode is already AUTODOCKING. | unit + node |
| 012-R51 | The supervisor shall **not** cancel the dock goal when the mode changes from AUTODOCKING to CHARGING or from CHARGING to CHARGED (D-39); the 001 cancel rule reads "mode not in {CLEANING, AUTODOCKING, CHARGING, CHARGED} while DOCKING". | unit |
| 012-R52 | When the mode is CLEANING, IDLE or unknown while DOCKING (a user `start` gives CLEANING), the supervisor shall cancel the dock goal within 0.5 s and publish NONE (the stock server does not read the mode). | unit |
| 012-R53 | When the result has `success = true` the supervisor shall publish NONE and an INFO `Notification` `DOCKED`. When `success = false` it shall retry the goal up to `dock_max_attempts` (default 2, `dock_retry_delay_s` 3 s apart), then publish an ERROR `Notification` `DOCK_FAILED` (with the error code) and NONE, and send no further goal in this episode (Art. VI.3); the orchestrator mode is not touched. The server's own `max_retries` is 1, so the worst case is `(1 + max_retries) * dock_max_attempts` approaches. | unit |
| 012-R54 | When a `StuckEvent` arrives while DOCKING, the supervisor shall cancel the dock goal, send `escape` (001-R07), and when it succeeds and the mode is AUTODOCKING, CHARGING or CHARGED, publish `DOCKING` and send a new goal, counted as an attempt (amends 001-R21: the resume submode for AUTODOCKING is `DOCKING` where `dock_goal_enabled` is true). | unit |
| 012-R55 | While DOCKING, the supervisor shall cancel the goal and count a failed attempt when no feedback or status update arrived for `dock_feedback_stale_s` (default 10 s: the staging phase may not publish periodic feedback; to confirm in T1216), and when the `DockRobot` action server is not available within `dock_server_wait_s` (10 s, times `sim_slowdown`) of the first goal: the robot then stays where it is, bounded by `dock_max_attempts` and `DOCK_FAILED` (D-45). | unit |
| 012-R56 | The supervisor shall not end AUTODOCKING, publish the mode or decide arrival (D-39). The `stop` request of 005-R30 is unchanged (one per idle episode; resend is Q-27). | inspection + unit |
| 012-R57 | Where `dock_goal_enabled` is false every supervisor row behaves as before this spec. | unit (regression) |
| 012-R58 | The supervisor shall treat the robot as **docked** from a successful `DockRobot` result (or the initial state of the scene, parameter `start_docked`, default true in the simulator launch) until an `UndockRobot` success or a cancelled goal that moved the robot. While docked, when the mode becomes CLEANING (a `start` from CHARGED, CHARGING or AUTODOCKING, or CHARGING ending in CLEANING after a charge without the stop latch), the supervisor shall publish `DOCKING` (reason `undock`), send an `UndockRobot` goal on `/myRobot/undock`, and send `cover_room` (or an `Explore` goal) **only after the undock result is a success**. It shall never send a coverage or exploration goal while docked. | unit |
| 012-R59 | When the `UndockRobot` goal fails (any result with `success = false`, or no answer within `undock_timeout_s`), the supervisor shall retry it up to `undock_max_attempts` times (default 2, `undock_retry_delay_s` 3 s apart), then publish an ERROR `Notification` `UNDOCK_FAILED` with the error code, publish NONE, send **no** coverage goal, and keep the stop lock and the orchestrator untouched; the robot stays docked and the next `start` begins a new episode with a fresh attempt counter. A `StuckEvent` while undocking cancels the goal and counts as a failed attempt (no escape: the pocket is the cause, and the escape would plan from the dock). The goal is cancelled when the mode leaves CLEANING. | unit + node |
| 012-R62 | The profile `dock` block shall carry `dock.undock_distance_m` (default 1.0, equal to `dock.staging_distance_m`: the backing-out ends at the staging pose in front of the pocket) and the dock database shall be generated so that the stock server's undock target is that staging pose; the pocket geometry (beam origin (4.100, 5.386), yaw -pi, docked base (4.100, 5.216), beam clear 2.0 m, pocket 0.59 m wide, margin about 0.11 m per side) is recorded in the block as `dock.pocket_width_m` (0.59) for the site check. | unit |
| 012-R63 | The robot starts docked in the simulator: the scene copy places it at the docked base pose and `start_docked` is true there; no code path shall call `NavigateToPose` while the robot is docked (the staging navigation of `DockRobot` starts from outside the pocket and is not affected). | unit + sim |

### Distros and tests

| ID | Requirement | Verification |
|---|---|---|
| 012-R60 | Every ROS part of this spec (`vacuum_dock`, the bridge node, the launch, the supervisor rows, the conformance tests) shall build and pass on Jazzy and Lyrical with the same code (Art. X); `opennav_docking` is an `exec_depend` (rosdep keys verified for both distros); no `Pose2D` (D-17); no distro-specific code. | CI matrix |
| 012-R61 | Tests that need CoppeliaSim (R35, R40, the live docking run) run locally and are marked (Art. V.3); results in `deploy/measurements/dock-live.md`. | marker |

## Conformance tests for any dock strategy

`test_dock_conformance.py` in `vacuum_contract_tests`, parametrized by strategy (`example`, `opennav`, and any
installed strategy name through `DOCK_STRATEGY_UNDER_TEST`, which is what `dock_strategy_check <name>` sets). The world is a **fake harness** (not the simulator): a 2D
kinematic robot driven by the `Twist` on `mux/docking`, a beam model with the course law, TF `map -> my_robot_odom ->
base_link`, `/myrobot/odom`, a `BatteryState` and mode publisher, a fake `NavigateToPose` server that moves the robot on a
line and can fail or hang, and the real `dock_pose_estimator` for the `opennav` run. A strategy passes when all pass on both
distros; the stub passes first (Art. IV.2). Whether the stock server passes every row unchanged is **unknown until T1216**;
a failing row is a finding to resolve by configuration, a supervisor rule or a documented exemption (never by editing the
Nav2 package).

| ID | Test | Requirement |
|---|---|---|
| C01 | Node `docking_server`, lifecycle, activated by a Nav2 lifecycle manager (`bond_timeout: 0.0`); three configure/activate/deactivate/cleanup cycles | R01, R13 |
| C02 | `/myRobot/dock` (`DockRobot`) and `/myRobot/undock` (`UndockRobot`) exist while active | R01 |
| C03 | Goal rejected while inactive; a second goal preempts or is refused, never runs in parallel | R02 |
| C04 | Over a full run the only `Twist` topic published by the node is `mux/docking`, unstamped | R03 |
| C05 | No `Twist`, or zero, when idle, and from 0.5 s after end, cancel and deactivate | R04 |
| C06 | Cancel and deactivate in the staging phase cancel the fake Nav2 goal within 1.0 s | R05 |
| C07 | The fake Nav2 goal and `mux/docking` commands are never active together (fake server hangs, then completes) | R06 |
| C08 | Feedback `state` in the set, 1 Hz or faster in CONTROLLING | R07 |
| C09 | No beam and no prior, or a hanging Nav2: the goal ends with an error code within the configured bounds | R08, R10 |
| C10 | From the staging pose with the beam: `success = true`, robot within `docking_threshold` of the docked pose, silent after; forcing the mode to CHARGING and `BatteryState` CHARGING at once with the robot far gives no success | R09, R16 |
| C11 | No beam and `no_beam_policy: silent`: `FAILED_TO_DETECT_DOCK` (904) | R10 |
| C12 | Speed caps over the whole run | R11 |
| C13 | `UndockRobot` from the docked pose reaches the staging pose, success, final speed zero, no `NavigateToPose` goal sent, no global planner needed (the fake Nav2 server refuses plans from the pocket) | R12, R62 |
| C13b | `UndockRobot` while the mode flips AUTODOCKING to CHARGING to CHARGED mid-dock history (battery CHARGING, then DISCHARGING): the undock still succeeds (`hasStoppedCharging` follows the IA368II battery status, true in CLEANING); a blocked robot (fake world obstacle behind) ends with an error code within `max_undocking_time`, silent after | R12 |
| C13c | Supervisor sequence (fake dock server and fake `cover_room`): start from CHARGED while docked gives undock then cover; failed undock gives retries, `UNDOCK_FAILED`, no cover goal, no `NavigateToPose` | R58, R59 |
| C14 | No mode, no stop lock, no `start_stop` call from the node | R14 |
| C15 | Launch: unknown `dock_strategy` fails with the list; `ia368ii` starts no `docking_server`; others start it; `mux/docking` has exactly one publisher in each case; the `autodocking_server` sink has no subscriber | R20, R21 |
| C16 | Launch: `beacon:=sim` leaves one publisher per charging-base topic and the remaps are node-scoped (`behaviour_server` subscribes to the real topic); `opennav` with `beacon:=ia368ii` fails | R22 |
| C17 | `enable_stamped_cmd_vel`, `odom_topic`, `fixed_frame` set explicitly; on Lyrical the `cmd_vel` type is `Twist` | R25, Art. X.3 |
| C18 | Manifest: valid against the schema; exactly one node named `docking_server`; every node a lifecycle node; the named manager exists or is declared; unknown name gives `StrategyError` with the list | R70 |
| C19 | Plug and play: the strategy starts with **only** `dock_strategy:=<name>`, with no edit of our files (the test runs from a clean copy of the launch configuration); its nodes appear in the node list of its manager | R71, R23 |
| C20 | Telemetry: `/myRobot/telemetry/docking_server` at 1 Hz with the keys, and `goals_total` follows the goals sent | R72 |
| C21 | Private topics: every topic published by the strategy nodes other than `mux/docking`, `/navigate_to_pose` and the two action interfaces is under `/myRobot/dock/` and listed in the manifest | R70, Q-45 |
| C22 | A strategy with `requires: {nav: true}` is refused with `nav:=false`; a strategy hosted by `own` has its manager started and stopped with it | R75, R23 |

Pure tests (no graph): estimator core (R31, R32), `dock_block`, database generation, `check_dock_site`, `sim_slowdown`
scaling, `resolve_dock_strategy`, the supervisor rows.

## Plug and play (D-44)

### The manifest

`dock_strategy.yaml`, installed at `<share>/<package>/dock_strategy.yaml`; the package registers it by installing an empty
marker file at `share/ament_index/resource_index/vacuum_dock_strategies/<package>` (CMake `ament_index_register_resource`, or
a `data_files` entry for `ament_python`). One file may declare several strategies.

```yaml
schema_version: 1
strategies:
  - name: example                      # the value of dock_strategy:=
    description: "does not move; the minimum a third party must implement"
    nodes:                             # started by our launch, in this order
      - {package: vacuum_dock_example, executable: dock_example, name: docking_server,
         params: [config/example.yaml], lifecycle: true, receives_profile: true}
    remaps: {}                         # extra remaps; cmd_vel, dock_robot, undock_robot are added by the host
    lifecycle_manager: own             # nav | core | own
    requires: {nav: false, beacon: any, ros_packages: []}
    timeout_params: []                 # parameters of the nodes that sim_slowdown multiplies (012-R24)
    private_topics: []                 # topics under /myRobot/dock/, checked by dock_strategy_check
    profile_adapter: null              # optional "module:function": DockProfile -> parameter dict
    supports: {undock: true}
```

Rules: exactly one node is named `docking_server` and it serves the two actions; every node is a lifecycle node (Art. III.2;
a plain node needs an entry in `node_classification.yaml` with its reason, D-26); `receives_profile: true` hands the
`dock.*` block to the node as parameters; `profile_adapter` lets a strategy derive its own configuration from the profile
(for `opennav` it writes the dock database and `staging_x_offset`), so the launch holds no strategy-specific code. The
built-in manifests are in `vacuum_dock`: `ia368ii` (`nodes: []`, `supports: {action: false}`, which sets
`dock_goal_enabled` false) and `opennav` (the stock server in `nav`, plus `dock_pose_estimator` in `core`, `requires: {nav:
true, beacon: sim}`).

### Hosting by manifest

The launch reads the manifest and adds each node to the node list of the manager the manifest names. `nav` suits a Nav2
consumer (D-42, the default). `core` suits a strategy with no Nav2 dependency, with the risk of Q-44. `own` starts a
`nav2_lifecycle_manager` named `lifecycle_manager_dock_<name>` with `bond_timeout: 0.0` for the strategy's nodes; the launch
appends it to the sequencer's `managers` after `nav`, and it is **optional-class**: a failure to activate it degrades docking
(the supervisor ends in `DOCK_FAILED`) and is not fatal (005-R36 amendment, Q-44). A strategy that needs Nav2 and is hosted
by `core` or `own` must declare `requires: {nav: true}`; the host refuses to start it with `nav:=false`.

### Discovery and errors

`available_strategies()` (pure; lists `get_resources('vacuum_dock_strategies')` and reads each manifest), `StrategyError`
(names the available strategies and the offending manifest field), `resolve_strategy(name)`; the same style and the same
test shape as `robot_profile.py` (`available_robots`, `ProfileError`, `resolve_params_file`) of spec 011 (branch
`feat/robot-descriptor`, PR #81, not on `main`). `ros2 run vacuum_dock dock_strategy_check --list` prints the names.

### The acceptance command

`ros2 run vacuum_dock dock_strategy_check <name> [--report file]` starts the conformance harness (the fake world, 012 C-tests)
against the strategy, prints one line per test, writes the report, and exits 0 only when every test passes; the same suite
runs in CI for the built-in strategies (`stub`/`example`, `opennav`). A strategy is *accepted* when the command passes on
both distros; the default is already `opennav` (D-45), so the simulator run is an acceptance measurement.

### The worked example

`vacuum_dock_example` is a separate package (what a third party copies): one manifest, one lifecycle node `docking_server`
(about 80 lines) serving `DockRobot` and `UndockRobot` without moving the robot, publishing only a zero `Twist` on
`mux/docking`, and a README listing the minimum: the node name, the two actions, the error codes, `mux/docking` only,
unstamped `Twist`, the manifest. It passes `dock_strategy_check` and is the stub of Art. IV.

### Deliberately not plug and play

The profile `dock` block values (dock pose, beam, staging distance); the scene dock object and its beacon script
(012-R35, R40); the supervisor policy (`dock_max_attempts`, undock rules, the DOCKING submode, D-39, D-43); the action
contract itself, the mux input `mux/docking` and its priority 40; the common telemetry topic; the `topics.yaml` entries for
the contract. A strategy cannot change these: it adapts to them.

### Conflicts with the constitution and the sequencer (for the owner)

- **Art. I:** strategy-private topics need the namespace reading of Q-45.
- **Art. II:** no conflict; a strategy is not IA368II code. The `ia368ii` strategy keeps the legacy remaps (D-05).
- **Art. III.2, III.3:** held by the checker (lifecycle nodes only, `mux/docking` only); a plain-node strategy needs a D-26
  entry.
- **Sequencer (005-R35, R36):** the static node lists in `lifecycle_core.yaml` and `lifecycle_nav.yaml` become generated at
  launch; core hosting can make a third-party failure fatal (Q-44); the `own` manager is new to the sequencer and is
  treated as optional-class.

## The undock step and the existing requirements (D-43)

- **Sequence.** `start` (or CHARGING ending in CLEANING) while docked: mode CLEANING, submode `DOCKING` (reason `undock`),
  `UndockRobot`, then NONE, then `cover_room`. The 001-R06 rule "mode CLEANING sends `cover_room` within 0.5 s" gains the
  exception "while docked, after the undock result" (amendment A3).
- **Early CHARGING flip.** IA368II reports CHARGING from 0.4 m, so a robot that only reached 0.4 m is not docked and has
  nothing to undock; the supervisor's docked flag comes from the `DockRobot` success (012-R58), not from the mode. A mode
  CLEANING while the dock goal still runs cancels it (012-R52) and the robot is not docked: the supervisor then sends
  `cover_room` as before. Battery status in CLEANING is DISCHARGING, so `hasStoppedCharging` is true at once and
  `UndockRobot` is not held up (conformance C13b).
- **Leaving CHARGED.** After a charge with the stop latch, CHARGED waits for an external `start`; that `start` takes the
  same undock-then-cover path. Without the latch CHARGING ends in CLEANING directly, the same path.
- **Escape.** An escape never plans from the dock; a `StuckEvent` while undocking is a failed attempt (012-R59).
- **Amendments to list (architect follow-up, A3):** 001-R06 (exception above); 001-R21 and the plan rows (R50 to R59);
  005-R30 (the dock-when-idle rule ends with docked, and the next cycle starts with an undock); spec 003 exploration
  (`explore_on_start`) also waits for the undock result; the `Notification` registry gains `UNDOCK_FAILED`;
  `Submode` `DOCKING` covers both directions.

## Contract needs

Nothing below is applied by this change (`topics.yaml` and `interfaces.md` are not edited; one contract change in flight at
a time). The architect applies it in a separate change once the owner approves the spec and no other contract change is in
flight (T1201). Everything is `since: "012"`. **No `.action` of ours is needed** (revision 2): the types are Nav2's.

**`topics.yaml`**

- `actions`: `/myRobot/dock` (`nav2_msgs/action/DockRobot`, owner `docking_server`) and `/myRobot/undock`
  (`nav2_msgs/action/UndockRobot`, owner `docking_server`), declared like `/navigate_to_pose` (third-party types, Art. II),
  only when the strategy is not `ia368ii`.
- `topics`: `/myRobot/dock/detected_pose` (`geometry_msgs/msg/PoseStamped`, owner `dock_pose_estimator`, QoS `default`);
  `/myRobot/telemetry/dock_pose_estimator` (`DiagnosticArray`, opennav only); `/myRobot/legacy/docking_cmd_vel` (`Twist`, owner
  `autodocking_server`, `sink: true`); `/myRobot/legacy/strengthSignal` and `/myRobot/legacy/relativeAngle` (`Float32`, owner
  `myrobot`, `sink: true`, only with `beacon:=sim`). Consumed Nav2 topics declared as third-party:
  `/local_costmap/costmap_raw` and `/local_costmap/published_footprint` (read by `docking_server`).
- `/myRobot/mux/docking`: owner becomes `docking_server` when `dock_strategy` is not `ia368ii` (today `autodocking_server`,
  D-05); `max_publishers: 1`.
- `/myRobot/charging_base/strengthSignal` and `relativeAngle` (**frozen**): owner `my_robot_charging_base_node` with
  `beacon:=sim`; type, QoS and meaning unchanged; note "published continuously, 0.0 = no beam" (D-41); `max_publishers: 1`.
- `topics`: `/myRobot/telemetry/docking_server` (`DiagnosticArray`, owner `dock_monitor`, 1 Hz; keys `active`, `state`, `goals_total`, `goals_succeeded`, `goals_failed`, `last_error_code`, `last_error_msg`, `strategy`), replacing the per-strategy telemetry; the wildcard namespace `/myRobot/dock/**` (Q-45).
- Resource type `vacuum_dock_strategies` of the ament index and the manifest schema (section "Plug and play"); launch arguments `dock_strategy` and `dock_params_file`.
- `lifecycle`: `lifecycle_manager_core` gains `dock_pose_estimator` (opennav only) and `dock_monitor`; `lifecycle_manager_nav` gains `docking_server` (only when
  the strategy is not `ia368ii`).
- `parameters.docking_server` (the stock node's parameters we set, values above: `enable_stamped_cmd_vel`, `odom_topic`,
  `fixed_frame`, `base_frame`, `controller.*` caps, timeouts, `max_retries`, `dock_plugins`, `simple_charging_dock.*`,
  `docks`), marked "third-party, set by `opennav_docking.yaml`".
- `parameters.dock_pose_estimator`: `rate_hz` (10.0), `signal_timeout_s` (0.6), `no_beam_policy` (`prior`), `strength_topic`,
  `angle_topic`, `map_frame` (`map`), `base_frame` (`base_link`), `telemetry_rate_hz` (1.0), and the `dock.*` keys handed by
  the launch.
- `parameters.dock_profile` (new group, validated by 011-R02 as amended): the `dock.*` keys of the table above.
- `parameters.supervisor`: `dock_goal_enabled` (true, set by the launch from the strategy manifest; false only for `ia368ii`), `dock_server_wait_s` (10.0), `dock_id` (`home_dock`), `dock_max_attempts` (2),
  `dock_retry_delay_s` (3.0), `dock_feedback_stale_s` (10.0), `dock_action` (`/myRobot/dock`), `undock_action`
  (`/myRobot/undock`), `start_docked` (false; true in the simulator launch), `undock_max_attempts` (2), `undock_retry_delay_s` (3.0), `undock_timeout_s` (60.0 times `sim_slowdown`).
- `parameters.skeleton_launch` and `parameters.dock_launch`: `dock_strategy` (`opennav`), `beacon` (`sim`), `dock_params_file` (empty).
- `parameters.sim_bridge`: node `my_robot_charging_base_node` with `rate_hz` and the `dock.*` signal keys;
  `parameters.sim_bridges_launch` starts it only with `beacon:=sim`.

**`interfaces.md`**

- The `Submode` constant `string DOCKING=DOCKING`.
- Notification registry: `DOCKED` (INFO, `supervisor`), `DOCK_FAILED` (ERROR, `supervisor`), `UNDOCK_FAILED` (ERROR, `supervisor`).
- Simulator interface: the float signals `<h>StrengthSignal` and `<h>RelativeAngle` (names to confirm), and the semantics of
  the two charging-base topics (strength formula, sign convention, 0.0 = no beam).

**Other specs and docs** (architect follow-ups after approval): record D-37 to D-42 in spec 000 and add `012-dock` to its map;
amendment A3 to 001 (R21, the cancel row, the plan rows) and to 005 (R30 wording on DOCKING); amend 011-R02 and D-36;
`docs/lifecycle-managers.md` and `node_classification.yaml`; the domain table of spec 000 section 7; `docs/architecture.md`
(a section for `docs/diagrams/f6-dock-flow.mmd`). For devops: `opennav_docking` is an `exec_depend` of `vacuum_dock`; rosdep
installs it in both images (CI time and image size to be checked).

**ROS domain IDs.** The space 1-232 is fully allocated (spec 000 section 7). The conformance suite lives in
`vacuum_contract_tests` and uses its range 190-219; `vacuum_dock` tests share it and run in the same `colcon test`
invocation as their owner, until the architect assigns a range.

## What remains from the course autodocking code

**Only measured facts and numbers, no code** (revision 1 proposed porting about 150 lines; `opennav_docking` makes them
unnecessary): the beam shape (+-7 degrees, 5 cm wide at the sensor), the strength law, the sign convention, the 0.10 m
charging distance, the rear-bumper-only and front-blind-zone facts (the final approach steers on the pose estimate, and an
UNDOCK reverses blind), the observation that a random-walk or sweep search found the dock in 0 to 5 of 6 course runs (so
none is used), and the tuned speeds as *reference values* for Q-31 (creep 0.07 m/s against the stock `v_linear_min` 0.1 and
the stuck-detector floor 0.05; the course turn-in-place floor 0.3 rad/s). The course `cmd_scale` quirk is not carried (our
bridge gain is 0.94 and 0.92, Q-28).

## Dependencies on measurements (sim-operator, PR #84)

Done: dock placement, beacon facts, sensor offset, battery decay, the Kinect occlusion finding (resolved by 012-R35), wheel gain, real-time
factor, Nav2 pocket margins (facts table). Still needed: the exact signal names (T1214); the `opennav_docking` conventions
that only the sources define (T1216); whether the laser sees the non-respondable dock and cabinets (Q-37); the approach test
with the real server in the pocket (T1223).

## Open questions

- **Q-27 (owner):** the brief says the dock request is resent in a bounded way; 005-R30 as merged says **no resend**. This
  spec keeps 005-R30 and bounds only the `DockRobot` goal retries (012-R53). Resend the `stop` request too?
- **Q-28 (ros-dev, owner):** wheel gain 0.94 linear and 0.92 angular: compensate in the bridge profile or leave to the
  closed loop? The graceful controller is closed-loop, so the default is to leave it.
- **Q-29 (resolved, A):** the dock pose is in `map`, derived from the measured start pose and yaw (profile table). The `opennav_docking` server uses `fixed_frame: my_robot_odom` (odometry and controller) and the dock database frame `map`; the transform between them is the static identity from 003-R30. **To verify (T1216, T1223):** that the server accepts a dock frame different from `fixed_frame` through that static transform, and that `/myrobot/odom` is expressed in the same frame as the recorded start (not in the world frame), otherwise the derivation changes. **Future work:** a real SLAM `map` frame is not anchored at the start pose, so the dock pose would have to be relearned (for example from the first dock detection); spec 000 section 8 already lists the frame anchoring.
  convert with the recorded start pose (012-R42) or make the dock the map origin (spec 000 section 8).
- **Q-30 (answered, PR #84):** beacon protocol and robot facts; exact signal names to read in T1214.
- **Q-31 (sim-operator, ros-dev):** docked strength 0.96 against the 0.95 contact strength (margin 0.01); how `isDocked` of
  `SimpleChargingDock` decides (unverified): tune `docking_threshold` (0.05) against the pose estimate; the stuck detector's
  reaction to the last approach (`v_linear_min` 0.1 is above its 0.05 floor, but the server stops at the dock).
- **Q-32 (ros-dev):** sign convention: our bridge gives positive angle = dock on the left (R35); the IA368II placeholder
  steers with `-0.5 * angle` (a sink in non-`ia368ii` runs).
- **Q-33 (resolved, D-45):** `opennav` is the default now. Acceptance measurements, recorded in the delivery as validated or not validated with numbers: conformance C01 to C22 green on both distros; 2 of 2 dockings from each of 3 start poses (6 dockings, all must succeed) in the simulator (with the undock before each coverage start; all 6 must succeed). Reporting rule: unmet at 2026-12-03 12:00 means the delivery says so plainly.
  green and 2 of 2 simulator dockings from each of 3 start poses (6 dockings, all must succeed).
- **Q-34 (settled by D-43):** the global planner cannot plan from the docked pose (measured, the pocket is inside the inflation), so every cycle starts with `UndockRobot`; the open part is Q-43.
- **Q-43 (open risk, validation task T1219, not a reason to move the dock):** the dock controller must back the robot out of a pocket 0.59 m wide with about 0.11 m margin per side, driving blind (rear bumper only, no rear sensor), possibly inside the costmap inflation where `use_collision_detection` may refuse. If the real controller cannot do it, tune `undock` tolerances and speeds, turn collision detection off for the undock, or use a fixed-distance reverse (`BackUp`/`DriveOnHeading`-style) behind the same action contract; the dock stays where it is.
- **Q-35 (settled by D-44):** out-of-tree strategies are packages with a manifest, found through the ament index; no plugin registry.
  only (Art. IX.1).
- **Q-36 (sim-operator):** beacon rate at the 0.125 real-time factor; `signal_timeout_s` is wall time.
- **Q-37 (sim-operator):** the dock and cabinets are not respondable: does the laser see them? If not, the costmap lacks the
  pocket walls; decide whether `controller.use_collision_detection` stays on.
- **Q-38 (resolved by the owner, 2026-11-29):** the Kinect stays detectable and `models/myRobot.ttm` is not changed; the dock beacon script answers for any object of the `/myRobot` tree (012-R35). Facts and numbers: `tools/sim_bench/DOCK_SCENE_FACTS.md` on `origin/chore/dock-scene-inspection` (PR #84, head 6977d08); this spec has not read that file and uses the figures the owner gave.
- **Q-39 (ros-dev):** is the external-detection route enough? If the stock `isDocked` and `isCharging` cannot use the
  beacon contact, the fallback is a C++ `ChargingDock` plugin (two builds, 1.3 and 1.5 APIs, Art. X.4 justification).
- **Q-40 (resolved, option A):** the default `opennav` `docking_server` runs under `lifecycle_manager_nav` (D-42).
- **Q-44 (owner, conflict with the sequencer):** a strategy whose manifest says `core` joins `lifecycle_manager_core`; a failure of any core node makes the sequencer declare FAILED_CORE and start nothing else (005-R36). A third-party strategy could therefore stop the whole robot from starting. Proposal: allow `core`, but the host logs a WARN and the sequencer treats a strategy that fails to activate as degraded, not fatal (needs an amendment of 005-R36); recommended hosting for a non-Nav2 strategy is `own`.
- **Q-45 (owner, Art. I reading):** strategy-private topics (for example `/myRobot/dock/detected_pose`) are not in `topics.yaml`. Proposal: one wildcard entry for the namespace `/myRobot/dock/` ("private to the selected strategy, declared in its manifest, checked by `dock_strategy_check`") instead of one contract change per strategy. Needs the owner to accept that reading of Art. I.1.
- **Q-41 (sim-operator):** whether the measured docked position (4.100, 5.216) is the TF `base_link` origin or the model
  origin; fixes `dock.sensor_forward_m` and the docked base pose.
- **Q-42 (resolved, A):** no beam means the profile pose is the prior; the beam refines inside the wedge (D-45).

## Definition of done

- 012-R01 to R26, R30 to R35, R70 to R75, R41, R50 to R61 tested; conformance C01 to C22 green for `example` and `opennav` on Jazzy and
  Lyrical in Docker.
- The simulator run (R35, R40, R61): dock scene prepared, strength-versus-distance table recorded, the docking result in
  `deploy/measurements/dock-live.md`.
- `opennav` is the default (D-45). The delivery reports, for the conformance run and the simulator docking run, **validated**
  or **not validated** with the numbers (2 of 2 from each of 3 start poses, 6 dockings in all, and C01 to C22 on both distros). If they are not met by
  2026-12-03 12:00, the delivery says so plainly; the default does not change and the failure path of D-45 (bounded
  retries, `DOCK_FAILED`, the robot stays where it is) applies.
