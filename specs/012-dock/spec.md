# 012: Dock (Nav2 `opennav_docking` as the default strategy, pluggable, simulated beacon, dock in the robot model)

Status: revision 2 (2026-11-29: the owner chose `opennav_docking` as the default strategy); implemented and merged to `main`
(PR #89); simulator acceptance run D-45 passed with qualifiers (Jazzy only, see "Open items and validation status"); conformance C06 and Lyrical in the simulator open · Depends on:
001 (skeleton, mux, supervisor), 003 (map and `map -> my_robot_odom` TF, 003-R30), 005 (Nav2 chain, stuck and escape,
005-R30 dock request), 011 (robot profile) · Used by: 009b
(CHARGED is the sync window), 006 (the dock job that sends `start`)

Numbering: spec 012. Decisions **D-37 to D-45**
(D-32 to D-36 are taken by proposals of 009b, 009c and 011) and open questions **Q-27 to Q-43** (Q-25 and
Q-26 are the highest used by those specs). Tasks are T12xx.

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

**Unverified** (only in the `.cpp` sources, not installed): how `isDocked()` of the stock dock plugin decides (the
parameter `docking_threshold` 0.05 and `use_stall_detection` suggest: distance from the base to the dock pose, or stall);
how `isCharging()` decides (`use_battery_status` and `charging_threshold` suggest: `BatteryState` status or current); the
orientation convention of the dock pose yaw and the sign of `staging_x_offset` for a forward dock (the upstream README
says negative is behind the dock pose; not read here); whether `use_external_detection_pose` makes `getRefinedPose` fail
when no message is newer than `external_detection_timeout`; the exact feedback rate outside CONTROLLING. T1216 checks each
on both distros. With the plugin of 012-R16 the `isCharging()` item no longer affects this configuration. The yaw convention and the sign of
`staging_x_offset` behaved as assumed in the fake world (PR #89).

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
| D-40 | Proposed (owner decision, 2026-11-29: use `opennav_docking`) | The default strategy `opennav` is the **stock** `opennav_docking` server with the **stock** `SimpleNonChargingDock` plugin (012-R16) configured with `use_external_detection_pose: true`, plus **one node of ours**, `dock_pose_estimator`, that turns the beacon into a `PoseStamped` on `/myRobot/dock/detected_pose` (remapped from `/detected_dock_pose`). **No C++ plugin, no approach controller, no phase machine.** The server uses `NavigateToPose` for the staging pose (our Nav2, `nav:=true`) and its own graceful controller for the final approach. | A beacon does not fit the pose-based plugin interface directly (next section); the stock plugin already accepts an external pose, so the adapter is a small Python node instead of two C++ builds against two Nav2 APIs. |
| D-41 | Proposed (owner decision b; remaps are Art. II adaptation 2) | The beacon is **real in the simulator**: a script on the dock object answers with the course formula, and a new `vacuum_sim_bridge` node `my_robot_charging_base_node` publishes `/myRobot/charging_base/strengthSignal` and `relativeAngle` **continuously** (10 Hz) with **0.0 meaning "no beam"**. The launch remaps the two charging-base outputs of `myrobot_server` to sinks (`/myRobot/legacy/strengthSignal`, `/myRobot/legacy/relativeAngle`) when `beacon:=sim`, node-scoped, and the `autodocking_server` output to `/myRobot/legacy/docking_cmd_vel` when `dock_strategy` is not `ia368ii` (as D-04 does for `cleaning_server`). The battery stays simulated by IA368II (D-08). `my_robot_charging_base_node` is one more plain node under the **D-26 exception of D-27, approved by the owner on 2026-11-29**: it is a plain node like the other `vacuum_sim_bridge` bridges and is added to the D-27 list (and to `docs/lifecycle-managers.md`). | Two publishers on the frozen topics would mix the random fake with the real beam. Publishing only inside the beam would leave `behaviour_server._near_base` True after a dock, so the next AUTODOCKING would flip to CHARGING at once. |
| D-43 | Decided by the owner (option A, 2026-11-29; measured by the sim-operator, `tools/sim_bench/BATTERY_50_RUN.md` on `origin/chore/dock-scene-inspection`: coverage failed 22 s after start) | **Coverage never plans from the docked pose.** The robot starts docked and the pocket centre puts the docked robot 0.17 to 0.19 m from the wall, inside the Nav2 `robot_radius` 0.18 and `inflation_radius` 0.35, so the global planner cannot plan from there. Every cycle therefore starts with `UndockRobot` (the stock server backs out a fixed distance to the staging pose **without the global planner**) and only then `CoverRoom`: the supervisor sequence on a `start` from CHARGED, CHARGING or AUTODOCKING while docked is undock, then cover. The same applies after a charge, when the robot leaves CHARGED. Undocking is mandatory, no longer optional (`undock_on_start` is removed; 012-R58 and R59). If undock fails, the robot stays docked and notifies; it never plans from the dock. | The measured failure; the planner is the wrong tool inside the pocket, the dock controller is the right one. The dock is not moved (owner: the backing-out is a validation task, not a reason to relocate). |
| D-42 | Decided by the owner (Q-40 = A, 2026-11-29; replaces the `dock_server` wrapper of revision 1) | `docking_server` is a **Nav2 node**: it lives in `lifecycle_manager_nav`, not in `lifecycle_manager_core`. It was verified to run under a manager named `lifecycle_manager_core` with `bond_timeout: 0.0`, so either works; nav is recommended because the server needs `NavigateToPose` and the local costmap topics, and a Nav2 failure already stops automatic motion (005-R36). `dock_pose_estimator` is ours and lives in `lifecycle_manager_core`. | Same family as `controller_server`; the core manager keeps the nodes that work without Nav2 (stop guard, supervisor, stubs). The owner may prefer core (Q-40). |
| D-44 | Proposed (owner design requirement, simplified 2026-11-29: only what the owner's own use needs) | The dock strategy is selected by **one launch argument**, `dock_strategy:=<name>`, and described by **one small manifest** per strategy, `dock_strategy.yaml`, kept in `vacuum_dock/strategies/` (the way `robots/<name>.yaml` is kept for spec 011). The manifest names the nodes the launch starts, the manager that owns them (**`nav` or `core` only**), the parameter files, the timeout parameters that `sim_slowdown` scales, and an optional profile adapter. Discovery lists the manifests and an unknown name fails with the list (the style of spec 011 `robot:=<name>`). `dock_strategy_check <name>` runs the conformance suite against a strategy. The stub is one of the strategies (the worked example). The host publishes the common telemetry (`dock_monitor`). The owner adds a strategy by writing its package, a manifest, and any new topics in `topics.yaml` in the same change (Art. I as it stands). **Not done, out of scope (D-44a):** an `own` lifecycle manager (a strategy hosted by `core` that fails to activate makes the sequencer declare FAILED_CORE, and whoever plugs one accepts that; `own` is future work), discovery through the ament index, wildcard or manifest-declared topics, a parameter-file override argument, third-party packaging, README and examples for outsiders. | The only person who will add strategies is the owner, who edits `topics.yaml`, launch files and the manifest without trouble; engineering for hypothetical third parties costs days that are not there. |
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

The default strategy is configured by `vacuum_dock/config/opennav_docking.yaml` (the generated parts come from the profile).
Excerpt; the file is authoritative (it also sets the speed caps and the server timeouts):

```yaml
docking_server:
  ros__parameters:
    enable_stamped_cmd_vel: false          # D-13: Lyrical defaults to true (verified), Jazzy to false
    odom_topic: /myrobot/odom              # Lyrical only; Jazzy ignores it (D-07)
    fixed_frame: my_robot_odom             # the default is "odom" on both
    base_frame: base_link
    dock_plugins: [beacon_dock]
    beacon_dock:
      plugin: opennav_docking::SimpleNonChargingDock   # see 012-R16
      use_external_detection_pose: true
      external_detection_rotation_roll: 0.0    # defaults are -1.57, 1.57 (camera-style frames)
      external_detection_rotation_pitch: 0.0
      external_detection_rotation_yaw: 0.0
      external_detection_translation_x: 0.0    # default -0.2
      external_detection_timeout: 1.0
      staging_x_offset: -1.0               # generated from dock.staging_distance_m
    docks: [home_dock]
    home_dock: {type: beacon_dock, frame: map, pose: [0.0, 0.0, 0.0]}   # generated from the profile (dock.frame_id = the odometry frame, derived from the start pose, 012-R27)
    max_retries: 0                         # 012-R83: the supervisor adds its own bounded attempts (012-R53)
    controller: {k_delta: 3.0, use_collision_detection: true, dock_collision_threshold: 0.4, transform_tolerance: 0.1}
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
| `dock.frame_id` | string | `my_robot_odom` | **Q-29 = A (owner), amended by 012-R27 (2026-12-03):** every dock pose in the block is expressed in the frame of this key, the odometry frame, which starts at the docked pose. With the static map (`map -> my_robot_odom` identity from the recorded start pose, 003-R30) it is the same pose as in `map`; under SLAM with loop closing off `map -> my_robot_odom` drifts (up to about 1.5 m and 14 degrees in the 2026-12-03 runs), so a dock pinned in `map` ends up in the pocket wall of the SLAM map. The robot starts docked, so the dock sits at the frame origin region: the values below are **derived from the measured start pose and its measured yaw** by a pure helper `world_to_map(world_pose, start_pose)`, not typed by hand | all |
| `dock.x`, `dock.y` | double | derived (odom frame) | beam origin in `dock.frame_id`: the world beam origin (4.100, 5.386) converted with the recorded start pose; the docked base is at the frame origin by construction | scene script, estimator |
| `dock.yaw` | double | derived (odom frame) | direction the beam points, out of the dock, in `dock.frame_id` (world -y, i.e. the docked base heading plus pi) | all |
| `dock.beam_half_angle_deg`, `dock.beam_range_m` | double | 7.0, 2.0 | wedge; `strength = 1 - d / beam_range_m` | scene script, estimator |
| `dock.contact_distance_m` | double | 0.10 | the course Charging distance; docked, the sensor is 0.080 m from the beam origin (strength 0.96) | estimator, scene script |
| `dock.docked_base_x`, `dock.docked_base_y`, `dock.docked_base_yaw` | double | derived (odom frame): about (0, 0, 0), the start pose; **verify** | the base pose when docked, in `dock.frame_id`; becomes the `opennav_docking` dock pose; its yaw is the direction of travel into the dock | database generation, estimator |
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
| 012-R15 | The conformance suite shall pass for `stub` and for `opennav` on Jazzy and Lyrical; a third-party strategy passes the same suite before it is selected (Art. IV.2). | CI + local |
| 012-R16 | The `opennav` configuration shall use the stock `SimpleNonChargingDock` plugin and shall not set `use_battery_status`: arrival does not depend on `BatteryState` (012-R09), and a server that never docked since its start can undock (012-R63; `SimpleChargingDock` refused that). The charge state remains the orchestrator's (D-39, D-08). Consequence: `UndockRobot` always backs out, also when the robot is not in the dock. | unit (`test_dock_config.py`) + conformance C10 |

### Selection and launch

| ID | Requirement | Verification |
|---|---|---|
| 012-R20 | `skeleton.launch.py` and `vacuum_dock/launch/dock.launch.py` shall accept `dock_strategy:=<name>` (D-38, D-44; **default `opennav`**, D-45), `beacon:=sim` or `beacon:=ia368ii` (**default `sim`**) The name resolves through the manifests in `vacuum_dock/strategies/` (012-R70). An explicitly named unknown strategy fails the launch at startup with the list of available names; an unresolvable **implicit** default (package missing, invalid manifest) logs an ERROR and starts `ia368ii` with `beacon:=ia368ii` instead (D-45). | launch_testing |
| 012-R21 | With `ia368ii` (a manifest with no nodes) the launch starts no `docking_server`, keeps D-05, and the supervisor `dock_goal_enabled` is false. With any other strategy the launch starts the nodes of its manifest, remaps the `autodocking_server` output to `/myRobot/legacy/docking_cmd_vel` and sets `dock_goal_enabled` true. Exactly one node publishes on `mux/docking` in each case. | contract (live graph) |
| 012-R22 | With `beacon:=sim` the launch shall start `my_robot_charging_base_node` and add to the `myrobot` entry of `IA368II_REMAPS` the remaps of its `strengthSignal` and `relativeAngle` outputs to the legacy sinks, **node-scoped** (`behaviour_server` must keep reading the real topics). `dock_strategy:=opennav` shall refuse `beacon:=ia368ii`. | launch_testing + contract |
| 012-R23 | `docking_server` shall be appended by the launch to `lifecycle_manager_nav` (the `opennav` manifest, D-42) or `lifecycle_manager_core` (a manifest that says `core`); `dock_pose_estimator` (opennav only) and `dock_monitor` are in `lifecycle_manager_core`; every node is in `node_classification.yaml` with its reason (D-26). | config test |
| 012-R24 | `sim_slowdown` shall scale the wall-clock bounds of the server named by the manifest (`dock_approach_timeout`, `initial_perception_timeout`, `wait_charge_timeout`, `rotate_to_dock_timeout`, `controller.transform_tolerance`, `beacon_dock.external_detection_timeout`) and the estimator `signal_timeout_s`; it shall not scale `silence_s`. At 0.125x (factor 8) the 30 s approach bound becomes 240 s. | config test |
| 012-R25 | The launch shall write the dock database and `staging_x_offset` from the profile (pure helper, no hand-copied numbers) and set `enable_stamped_cmd_vel`, `odom_topic` and `fixed_frame` explicitly (Art. X.3). | unit + launch test |
| 012-R27 | **Dock anchored in the odometry frame (E3, 2026-12-03).** The dock database entry, the staging pose derived from it, and the `detected_pose` of the estimator shall be expressed in `dock.frame_id` (default `my_robot_odom`), and the estimator shall read the robot pose as `dock.frame_id -> base_link`, not in `map`. The estimator shall log a WARN, once per crossing, when the robot is farther than `stale_anchor_warn_m` (15 m) from the odom origin (the odom anchor may be stale after long runs). The dock is a fixed object in the start frame; `map -> my_robot_odom` under SLAM is not, and the stock server navigates to a staging pose built from the database entry (the detection is used only after staging, where the 2 m beam of +-7 degrees is not visible from far away). With the static map the behaviour is unchanged. The profile may name `map` to restore the old anchoring; it is exact only while the odometry does not drift (ground-truth bridge odometry, or wheels over short runs). | unit + node |
| 012-R26 | `vacuum_dock` shall bring up alone (Art. III.1): `dock.launch.py` starts the strategy with a fake beacon and mux, without the simulator. | launch_testing |
| 012-R70 | `vacuum_dock` shall provide `available_strategies()`, `resolve_strategy(name)` and `StrategyError` (pure), reading the manifests in `vacuum_dock/strategies/*.yaml`; an unknown name shall fail with the list of available names, and an invalid manifest with the file and the field; the manager in a manifest shall be `nav` or `core` (any other value is a `StrategyError`). | unit |
| 012-R71 | Selecting a strategy shall need only `dock_strategy:=<name>`: the launch shall start the nodes of the manifest with the remaps (`cmd_vel`, `dock_robot`, `undock_robot`, `battery_state`), append `docking_server` to the `node_names` of the manager the manifest names, apply the profile adapter and the `sim_slowdown` scaling of the manifest's timeout parameters, without editing our launch files, the supervisor, the mux configuration or `topics.yaml` for the strategies that exist. The launch appends the name in the parameter override of the manager (a list append, no generated files). | launch_testing |
| 012-R72 | The host node `dock_monitor` (`lifecycle_manager_core`) shall observe the action interface (`/myRobot/dock/_action/status` and `feedback`, `/myRobot/undock/_action/status`) and publish the common telemetry `/myRobot/telemetry/docking_server` at 1 Hz with the keys `active`, `state`, `goals_total`, `goals_succeeded`, `goals_failed`, `last_error_code`, `last_error_msg`, `strategy`, so no strategy has to publish telemetry (D-20). | unit + node |
| 012-R73 | `ros2 run vacuum_dock dock_strategy_check <name>` shall run the conformance suite against the named strategy with the fake world, print one line per test and exit non-zero on any failure; it shall also verify that every topic the strategy's nodes publish or subscribe, other than the Nav2 and mux interfaces, is declared in `topics.yaml` (Art. I). | launch_testing |
| 012-R74 | The strategy `stub` (executable `dock_stub` in `vacuum_dock`, manifest `stub`) shall pass `dock_strategy_check` on both distros and is the worked example of the minimum a strategy implements (the node name, the two actions, `mux/docking` only, the manifest). | CI matrix |
| 012-R75 | **Logs.** Every strategy node and `dock_monitor` shall log at INFO each state transition and each action goal event, each with its reason: goal accepted (with the goal fields), feedback milestones (each change of `state`), result (success, error code, error message, duration), cancel (who asked), retry `n of N`, deactivation with a goal running. `dock_monitor` derives the goal events from the action status and feedback topics, so a stock server that logs little is still covered; the host never logs a bare "failed". | conformance C21 |
| 012-R76 | **Explicit errors.** Every error shall say what failed, in which component, which parameter or topic is involved, what was expected and what was seen, with a named code (for `DockRobot` the code of its constants, for host errors a named string code such as `DOCK_SERVER_ABSENT`, `NO_BEACON`, `NO_TF`, `NO_ODOM`). An unknown strategy lists the available names (R70). A missing dependency shall be reported by name together with the timeout used: `docking_server` absent (the action `/myRobot/dock` not available within `dock_server_wait_s`), no beacon (no `strengthSignal` within `signal_timeout_s`), no TF (`map -> base_link` not found within its timeout), no odometry (no message on the odometry topic within its timeout). No silent failure: an error that ends a goal reaches the log, the telemetry and, for the supervisor, the notification. | conformance C22 |
| 012-R77 | **Telemetry carries the error.** `/myRobot/telemetry/docking_server` shall carry `last_error_code`, `last_error_msg` (the explicit text of R76), `last_error_component`, the counters `goals_total`, `goals_succeeded`, `goals_failed`, `retries`, and `missing_dependency` (the name, or empty); it extends the keys of 012-R72. | conformance C20, C23 |
| 012-R78 | **Readable check report.** `dock_strategy_check <name>` shall print per test one line `PASS` or `FAIL` with the test id, the requirement IDs it verifies, what was checked, the expected value and the measured value; at the end a summary, and on failure a list of the failing requirement IDs, with a non-zero exit code. | conformance C24 |
| 012-R79 | **Supervisor notifications.** The supervisor shall log at the matching level, and publish in the `Notification` text, the same explicit message for `DOCK_FAILED`, `UNDOCK_FAILED`, `DOCK_REQUEST_FAILED` and `DOCK_REQUEST_OK`: the error code and name, the component (`docking_server`, the strategy, or `behaviour_server` for the request), the attempt `n of N` (for the request, the attempt number and the number of consecutive unanswered requests), the elapsed time, and the missing dependency when there is one, so the user sees what failed and why. | unit (supervisor) + C25 |
| 012-R80 | **Leaving the pocket after the undock (measured failure: after `UndockRobot` the robot faces the dock inside the pocket and `RegulatedPurePursuitController` reports a collision for every first coverage waypoint, `tools/sim_bench/MISSION_SIM_VALIDATION.md` D3).** Where `exit_pocket_enabled` is true (default) and `UndockRobot` succeeds, the supervisor shall keep the submode `DOCKING`, send an `Escape` goal (`event.cause = POCKET_EXIT`, `timeout_s = pocket_exit_timeout_s`) on `/myRobot/escape`, and start the cleaning rows (`CoverRoom`) only when that goal ends, **whatever its outcome**: a failed, rejected or lost exit goal (server absent, silent for `dock_feedback_stale_s`) is a WARN log and coverage starts as it did before this requirement. A `StuckEvent` during the exit starts no escape; a mode that leaves CLEANING cancels the goal. | unit + node |
| 012-R81 | `escape_server` shall serve a goal whose `event.cause` is `POCKET_EXIT` (outcome `auto`) with the fallback of 005-R11 started at once (no reverse, no primary attempts): sweep 360 degrees recording the front clearance, turn to the middle of the largest clearance, advance `pocket_exit_m` (default 0.8 m), stopping below `front_stop_m`; it reads the laser and odometry only, never the costmap, and publishes only on `/myRobot/mux/escape`. Its budget is `pocket_exit_budget_s` (default 20 s, scaled by `sim_slowdown`), and the configuration is refused at configure when the worst case (`3 pi / turn_speed_rad_s + pocket_exit_m / reverse_speed_m_s`) does not fit it. | unit |
| 012-R82 | **A failed undock is retried with a backoff (cloud run in the simulator: after a long idle the first undock aborted with `Collision detected` in 0.1 s, and the two attempts 3 s apart both failed).** The supervisor shall retry a failed `UndockRobot` up to `undock_max_attempts` times (default 4), waiting `undock_retry_delay_s` (default 3 s, scaled by `sim_slowdown`) before the second attempt and multiplying the wait by `undock_retry_backoff` (default 2.0) for each further one; each wait is logged. Only after the last attempt does 012-R59 apply (ERROR `UNDOCK_FAILED`, no coverage goal, the robot stays docked). | unit + launch |
| 012-R83 | **The staging navigation has no server-side retry (whole-system rehearsal: both dock attempts ended in `FAILED_TO_STAGE`).** The stock server stamps the staging pose when the dock goal is accepted and its internal retry resends that pose. With `max_retries: 0` a failed staging navigation ends the goal at once and the supervisor's next attempt (012-R53) sends a new goal with a fresh stamp, instead of a retry that `bt_navigator` rejects with `Lookup would require extrapolation into the past` once the stamp is older than the TF buffer (10 s). `bt_navigator.default_server_timeout` is 1000 ms (stock 20 ms): the 20 ms acknowledgement timeout fails `ComputePathToPose` on a mid-navigation replan (`RateController` 1 Hz, about 18 to 27 s into an otherwise progressing navigation, aligned with the periodic SLAM costmap resize), not only on the first navigation, and it also failed a coverage waypoint once (`skeleton.log` line about 1267 of `logs_full-1204-0049`). The stale-stamp half is inferred from log timestamps (`opennav_docking` reuses the staging pose stamped once at goal start in its retry loop; its source was not read). | unit |
| 012-R84 | **A new dock episode after a cool-down (whole-system rehearsal 2026-12-04: after `DOCK_FAILED` the supervisor stayed in AUTODOCKING with submode NONE for good; the cause was an intermittent `opennav_docking` collision check, `FAILED_TO_CONTROL` 905, on the final approach).** Where `dock_goal_enabled` is true, when a dock episode ends in `DOCK_FAILED` (012-R53) and the episodes of this run of docking are not exhausted (012-R85), the supervisor shall publish the ERROR `DOCK_FAILED` as before, keep the submode NONE, log at WARN `dock episode n of N failed: new episode in <t> s`, and wait `dock_redock_cooldown_s` (default 60 s, multiplied by `sim_slowdown` like `undock_retry_delay_s`, 012-R82; the node clock, wall time, as the other supervisor timers). When the wait ends and the conditions of 012-R50 hold at that instant (stop lock off, no goal running, mode in the set of 012-R50, submode NONE) it shall reset the attempt counter, clear `exhausted`, count episode `n + 1`, log at INFO `dock episode n+1 of N: starting`, and publish `DOCKING` and send a `DockRobot` goal exactly as 012-R50 (`navigate_to_staging_pose` true: a failed dock leaves the robot out of the pocket). The cool-down starts only from `DOCK_FAILED` of a `DockRobot` goal; `UNDOCK_FAILED` (012-R59) is not affected. The wait is cancelled, with the INFO log `redock cancelled: <reason>`, when a condition stops holding before it ends: the stop lock turns on, the mode leaves AUTODOCKING, CHARGING and CHARGED, a goal starts for another reason or `StuckEvent` handling takes the submode. A cancelled wait does not consume an episode. The supervisor sends no motion (Art. VI.1): the only effects are the goal, the notification and the log. | unit (`SubmodeMachine` with a fake clock) + node |
| 012-R85 | **The episodes are bounded and the end is a safe state (Art. VI.3).** The supervisor shall count the episodes of one run of docking: it starts at 1 with the first `DockRobot` goal after a mode change into AUTODOCKING (or after a reset), and `dock_max_episodes` (default 3, at least 1, a lower value is refused at configure) is the total including the first. When episode `dock_max_episodes` ends in `DOCK_FAILED` the supervisor shall, within 0.5 s and without waiting for any cool-down: (a) publish `true` on `/myRobot/mux/lock_stop` (the stop lock, 001-R19, 001-R22: released only by the reset service); (b) publish an ERROR `Notification` `DOCK_GAVE_UP` whose text carries the number of episodes, the sum of the attempts, the error code and name of the last failure, the component and the elapsed time since the first goal; (c) keep the submode NONE and the orchestrator mode untouched (no `Mode` value is added, Art. II); (d) send no further `DockRobot` goal until the reset service is called. The reset zeroes the episode count and the supervisor starts a new run by the level-triggered rule of 012-R50 if the mode is still AUTODOCKING, CHARGING or CHARGED with the robot not docked. The episode count is also zeroed, like `exhausted` today, when the mode leaves AUTODOCKING, CHARGING and CHARGED, and on a `DockRobot` success. Where `dock_goal_enabled` is false nothing changes (012-R57). The cloud and every optional module are not involved (Art. VII). | unit (`SubmodeMachine` with a fake clock) + node |
| 012-R86 | **Observable.** Every cool-down start, end and cancellation, every new episode and the safe state shall be logged with the episode `n of N`, the cool-down value in use (after the `sim_slowdown` scaling) and the reason; `DockRows.snapshot()` and the supervisor telemetry shall carry `dock_episode`, `dock_episodes_max`, `dock_redock_in_s` (remaining wait, 0 when none) and `dock_gave_up` (bool); `dock_redock_cooldown_s` is scaled by `sim_slowdown` in `slowdown.py` (`DOCK_WALL_CLOCK_PARAMS`). | unit |

### Pose estimator (`dock_pose_estimator`, ours)

| ID | Requirement | Verification |
|---|---|---|
| 012-R30 | The node shall publish `PoseStamped` on `/myRobot/dock/detected_pose` (header frame `dock.frame_id`, R27) at `rate_hz` (10 Hz): with a valid beam (`strength > 0.0` and younger than `signal_timeout_s`, 0.6 s) the pose computed from range, bearing, TF and the profile offsets; without a beam, per `no_beam_policy`. | unit (pure core) + node |
| 012-R31 | `BeaconPoseEstimator` (pure, no ROS) shall compute `d = beam_range_m * (1 - strength)`, the beam origin in the map and the docked base pose from the fixed profile vector and the prior yaw; it shall reject `strength` outside (0, 1] and angles outside [-pi, pi]. | unit |
| 012-R32 | The yaw of the published pose shall be the profile `dock.docked_base_yaw`; the estimator shall never publish a yaw derived from the bearing. | unit |
| 012-R33 | The node shall log every beam found or lost and publish telemetry at 1 Hz on `/myRobot/telemetry/dock_pose_estimator` (keys `beam`, `strength`, `angle`, `published`, `no_beam_policy`) (D-20). | node |

### Beacon (simulated, D-41)

| ID | Requirement | Verification |
|---|---|---|
| 012-R34 | `my_robot_charging_base_node` shall read the float signals `<h>StrengthSignal` and `<h>RelativeAngle` and publish `std_msgs/Float32` on `/myRobot/charging_base/strengthSignal` and `relativeAngle` at `dock.rate_hz`, **continuously**, with 0.0 / 0.0 meaning no beam. While the strength signal is **missing** it shall repeat the last valid pair for up to `beam_hold_s` (wall seconds, default 0.5 times `sim_slowdown`, 0.0 disables) after the reading it came from, and only then report no beam. The bridges launch and the dock launches take `sim_slowdown` (>= 1.0 for the bridges) separately and the two shall match: the hold must stay below the estimator `signal_timeout_s` (0.6 s times the dock factor, 012-R30), which a bridges factor above 1.2 times the dock factor breaks. A present but invalid strength, or a simulator error, drops the held pair at once. A torn reading (strength without angle) publishes nothing. | unit (fake `SimClient`) |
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
| 012-R50 | Where `dock_goal_enabled` is true, **while** the mode is AUTODOCKING, **or** (after an interrupted undock) AUTODOCKING, CHARGING or CHARGED, and the submode is NONE, the stop lock is off, no goal runs, the robot is not docked or an undock ended unfinished (it may still be `docked`, R58), and the attempts of this episode are not exhausted (R53), the supervisor shall publish the `DOCKING` submode within 0.5 s and send a `DockRobot` goal (`use_dock_id: true`, `dock_id` from its parameter) on `/myRobot/dock`; a `cover_room` goal is cancelled first (001-R21). An undock is **interrupted** when it had no success and was cancelled by a mode change, or another rule (for example the battery rule) took the submode out of `DOCKING`; the robot stays `docked` (R58), and the undock counts as interrupted until a dock or undock succeeds or a new undock begins. An undock that ends in `UNDOCK_FAILED` is not interrupted in this sense (the robot stays docked, R59), so only AUTODOCKING asks for the dock. `navigate_to_staging_pose` is true, except after an unfinished (interrupted or failed) undock, where it is false (R63); that dock goal has its own attempt count. Level-triggered: it also covers an escape that began in CLEANING and ends after the mode became AUTODOCKING (resume `DOCKING`), a lock reset in AUTODOCKING, and a supervisor activated while the mode is already AUTODOCKING. | unit + node |
| 012-R51 | The supervisor shall **not** cancel the dock goal when the mode changes from AUTODOCKING to CHARGING or from CHARGING to CHARGED (D-39); the 001 cancel rule reads "mode not in {CLEANING, AUTODOCKING, CHARGING, CHARGED} while DOCKING". | unit |
| 012-R52 | When the mode is CLEANING, IDLE or unknown while DOCKING (a user `start` gives CLEANING), the supervisor shall cancel the dock goal within 0.5 s and publish NONE (the stock server does not read the mode). | unit |
| 012-R53 | When the result has `success = true` the supervisor shall publish NONE and an INFO `Notification` `DOCKED`. When `success = false` it shall retry the goal up to `dock_max_attempts` (default 2, `dock_retry_delay_s` 3 s apart), then publish an ERROR `Notification` `DOCK_FAILED` (with the error code) and NONE, and send no further goal in this episode (Art. VI.3); the orchestrator mode is not touched. What follows the end of an episode is 012-R84 (cool-down and a new episode) and 012-R85 (the bound and the safe state), so the supervisor never parks silently. The server's own `max_retries` is 0 (012-R83), so the worst case is `dock_max_attempts` approaches. | unit |
| 012-R54 | When a `StuckEvent` arrives while DOCKING, the supervisor shall cancel the dock goal, send `escape` (001-R07), and when it succeeds and the mode is AUTODOCKING, CHARGING or CHARGED, publish `DOCKING` and send a new goal, counted as an attempt (amends 001-R21: the resume submode for AUTODOCKING is `DOCKING` where `dock_goal_enabled` is true). | unit |
| 012-R55 | While DOCKING, the supervisor shall cancel the goal and count a failed attempt when no feedback or status update arrived for `dock_feedback_stale_s` (default 10 s), except during `UndockRobot` (no feedback) and the `DockRobot` state NAV_TO_STAGING_POSE (published once), which are bounded by `undock_timeout_s` (the goal's `max_undocking_time` is 0.9 of it) and the server's `max_staging_time` (these bounds are measured from the send, so an unanswered goal request is bounded too); and when the action server is not available within `dock_server_wait_s` (10 s) of the request or disappears during a goal: the robot then stays where it is, bounded by `dock_max_attempts` and `DOCK_FAILED` (D-45). `sim_slowdown` scales `dock_server_wait_s`, `undock_timeout_s` and `dock_feedback_stale_s`. | unit |
| 012-R56 | The supervisor shall not end AUTODOCKING, publish the mode or decide arrival (D-39). The dock **request** (`start_stop` `stop`) follows 012-R64. | inspection + unit |
| 012-R57 | Where `dock_goal_enabled` is false every supervisor row behaves as before this spec. | unit (regression) |
| 012-R58 | The supervisor shall treat the robot as **docked** from a successful `DockRobot` result (or the initial state of the scene, parameter `start_docked`, default true in the simulator launch) until an `UndockRobot` success, and only that: a failed, cancelled or interrupted undock leaves it docked, even if the robot moved (`UndockRobot` has no feedback, so movement cannot be known). While docked, when the mode becomes CLEANING (a `start` from CHARGED, CHARGING or AUTODOCKING, or CHARGING ending in CLEANING after a charge without the stop latch), the supervisor shall publish `DOCKING` (reason `undock`), send an `UndockRobot` goal on `/myRobot/undock`, and send `cover_room` (or an `Explore` goal) **only after the undock result is a success**. It shall never send a coverage or exploration goal while docked. **Side effect (to be checked in the simulator):** after a partial undock is cancelled, then IDLE and then CLEANING, `UndockRobot` reverses the full distance again from the current pose without the planner; if it keeps failing and no beam is found, coverage stays blocked with a notification (`UNDOCK_FAILED`). | unit |
| 012-R59 | When the `UndockRobot` goal fails (any result with `success = false`, or no answer within `undock_timeout_s`), the supervisor shall retry it up to `undock_max_attempts` times (default 2, `undock_retry_delay_s` 3 s apart), then publish an ERROR `Notification` `UNDOCK_FAILED` with the error code, publish NONE, send **no** coverage goal, and keep the stop lock and the orchestrator untouched; the robot stays docked and the next `start` begins a new episode with a fresh attempt counter. A `StuckEvent` while undocking cancels the goal and counts as a failed attempt (no escape: the pocket is the cause, and the escape would plan from the dock). The goal is cancelled when the mode leaves CLEANING. | unit + node |
| 012-R62 | The profile `dock` block shall carry `dock.undock_distance_m` (default 1.0, equal to `dock.staging_distance_m`: the backing-out ends at the staging pose in front of the pocket) and the dock database shall be generated so that the stock server's undock target is that staging pose; the pocket geometry (beam origin (4.100, 5.386), yaw -pi, docked base (4.100, 5.216), beam clear 2.0 m, pocket 0.59 m wide, margin about 0.11 m per side) is recorded in the block as `dock.pocket_width_m` (0.59) for the site check. | unit |
| 012-R63 | The robot starts docked in the simulator: the scene copy places it at the docked base pose and `start_docked` is true there; no code path shall call `NavigateToPose` while the robot is docked (the staging navigation of `DockRobot` starts from outside the pocket and is not affected). | unit + sim |
| 012-R64 | **The dock request is retried indefinitely (owner, Q-27, 2026-11-29; supersedes the text of 005-R30 on resending, both the earlier "no resend" and the merged "up to 3 times").** The supervisor shall send the request (`start_stop`, `dock_command`) and shall regard it as confirmed **only when the IA368II mode becomes AUTODOCKING**. Until then it shall retry, never give up, every `dock_retry_period_s` (default 30 s; the first retries may use the shorter `dock_request_timeout_s`), and shall log every attempt at INFO with its number. After **3 consecutive unanswered requests**, and again after every further 3, it shall publish an ERROR `Notification` `DOCK_REQUEST_FAILED`; when the mode flips it shall publish an INFO `Notification` `DOCK_REQUEST_OK` with the attempt number and the elapsed time. Retrying stops only when the conditions of the request stop holding (the stop lock is on, a goal runs, the mode changed), logged as `dock retry cancelled: <reason>`. The bounded retries of the `DockRobot` goal (012-R53, then `DOCK_FAILED`) are a separate mechanism and stay bounded. | unit (`SubmodeMachine` with a fake clock) + node |

### Distros and tests

| ID | Requirement | Verification |
|---|---|---|
| 012-R60 | Every ROS part of this spec (`vacuum_dock`, the bridge node, the launch, the supervisor rows, the conformance tests) shall build and pass on Jazzy and Lyrical with the same code (Art. X); `opennav_docking` is an `exec_depend` (rosdep keys verified for both distros); no `Pose2D` (D-17); no distro-specific code. | CI matrix |
| 012-R61 | Tests that need CoppeliaSim (R35, R40, the live docking run) run locally and are marked (Art. V.3); results in `deploy/measurements/dock-live.md`. | marker |

## Conformance tests for any dock strategy

`test_dock_conformance.py` in `vacuum_contract_tests`, parametrized by strategy (`stub`, `opennav`, and any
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
| C13b | `UndockRobot` while the mode flips AUTODOCKING to CHARGING to CHARGED mid-dock history (battery CHARGING, then DISCHARGING): the undock still succeeds (the plugin reads no battery state, 012-R16); a blocked robot (fake world obstacle behind) ends with an error code within `max_undocking_time`, silent after | R12 |
| C13c | Supervisor sequence (fake dock server and fake `cover_room`): start from CHARGED while docked gives undock then cover; failed undock gives retries, `UNDOCK_FAILED`, no cover goal, no `NavigateToPose` | R58, R59 |
| C14 | No mode, no stop lock, no `start_stop` call from the node | R14 |
| C15 | Launch: unknown `dock_strategy` fails with the list; `ia368ii` starts no `docking_server`; others start it; `mux/docking` has exactly one publisher in each case; the `autodocking_server` sink has no subscriber | R20, R21 |
| C16 | Launch: `beacon:=sim` leaves one publisher per charging-base topic and the remaps are node-scoped (`behaviour_server` subscribes to the real topic); `opennav` with `beacon:=ia368ii` fails | R22 |
| C17 | `enable_stamped_cmd_vel`, `odom_topic`, `fixed_frame` set explicitly; on Lyrical the `cmd_vel` type is `Twist` | R25, Art. X.3 |
| C18 | Manifest: valid; exactly one node named `docking_server`; every node a lifecycle node; the manager is `nav` or `core`; an unknown name gives `StrategyError` with the list | R70 |
| C19 | Selection: the strategy starts with **only** `dock_strategy:=<name>`; `docking_server` appears in the node list of its manager | R71, R23 |
| C20 | Telemetry (host): `/myRobot/telemetry/docking_server` at 1 Hz with the keys, and `goals_total` follows the goals sent | R72 |
| C21 | Logs: over a full run (success, then a cancelled goal, then a failed goal with a retry) the log has an INFO line for the acceptance with the goal fields, each feedback `state` change, the result with code, message and duration, the cancel with who asked, and `retry n of N` | R75 |
| C22 | Errors: with no `docking_server`, no beacon, no TF and no odometry in turn, the error text names the component, the topic or parameter, the expected and the seen, and the timeout used; the code is a named code; an unknown strategy lists the names | R76, R70 |
| C23 | Telemetry error fields: after each failure of C22 `last_error_code`, `last_error_msg`, `last_error_component` and `missing_dependency` are set and the counters follow the goals and retries | R77 |
| C24 | The `dock_strategy_check` report: one line per test with id, requirement IDs, checked, expected and measured; a seeded failure gives a non-zero exit and lists the failing requirement IDs | R78 |
| C25 | Supervisor (fake dock server that fails, fake `start_stop` that does not flip the mode): the `DOCK_FAILED`, `UNDOCK_FAILED`, `DOCK_REQUEST_FAILED` and `DOCK_REQUEST_OK` notifications and log lines carry the code and name, the component, `n of N` or the attempt number, the elapsed time and the missing dependency; `DOCK_REQUEST_FAILED` after 3 and again after every further 3 unanswered requests; retries continue until the mode flips or the conditions stop holding (`dock retry cancelled: <reason>`) | R64, R79 |
| C26 | Supervisor re-dock episodes (fake dock server that fails the first `dock_max_attempts` goals, then succeeds; fake clock): `DOCK_FAILED`, cool-down, second episode with a fresh attempt counter and `DOCKED`; with a server that always fails, `dock_max_episodes` episodes, then `DOCK_GAVE_UP`, `lock_stop` true and no further goal until reset | R84, R85, R86 |

Pure tests (no graph): estimator core (R31, R32), `dock_block`, database generation, `check_dock_site`, `sim_slowdown`
scaling, `resolve_dock_strategy`, the supervisor rows.

## Plug and play (D-44, simplified)

Only what the owner's own use needs.

**The manifest** `vacuum_dock/strategies/<name>.yaml`:

```yaml
name: opennav                        # the value of dock_strategy:=
nodes:                               # started by our launch
  - {package: opennav_docking, executable: opennav_docking, name: docking_server, params: [vacuum_dock/config/opennav_docking.yaml]}
  - {package: vacuum_dock, executable: dock_pose_estimator, name: dock_pose_estimator, manager: core}
manager: nav                         # nav | core, the manager that owns docking_server
timeout_params: [dock_approach_timeout, initial_perception_timeout, wait_charge_timeout, rotate_to_dock_timeout]
profile_adapter: vacuum_dock.core.dock_config:opennav_params   # optional: DockProfile -> parameter dict
```

Built-in manifests: `ia368ii` (no nodes; `dock_goal_enabled` false), `stub` (`dock_stub`, `core`), `opennav`.

**Hosting.** The manifest names `nav` or `core`; the launch appends the node name to that manager's `node_names`. **Known
limit (stated plainly):** a strategy hosted by `core` that fails to activate makes the sequencer declare FAILED_CORE and
start nothing else (005-R36). Whoever plugs a core-hosted strategy accepts that. An `own` lifecycle manager, discovery
through the ament index, manifest-declared topics, a parameter-file override and third-party packaging are **future work**,
not designed here.

**Topics (Art. I as it stands).** A strategy with private topics adds them to `topics.yaml` in the same change;
`dock_strategy_check` only verifies that the topics a strategy uses are declared there (012-R73). `dock_pose_estimator`'s
`/myRobot/dock/detected_pose` is declared that way (Contract needs).

**Discovery and errors** copy spec 011 (`robot_profile.py`: `available_robots`, `ProfileError`, `resolve_*`; branch
`feat/robot-descriptor`, PR #81, not on `main`): `available_strategies()`, `StrategyError`, `resolve_strategy(name)`.

**The acceptance command.** `ros2 run vacuum_dock dock_strategy_check <name>` (012-R73). In CI it runs for `stub` and
`opennav`.

**The stub** (`dock_stub`) is the minimum a strategy implements and the stub of Art. IV: one lifecycle node
`docking_server` serving the two actions without moving, `mux/docking` only, plus the manifest.

**Not plug and play** (by design): the profile `dock` values, the scene dock and beacon script, the supervisor policy
(`dock_max_attempts`, the undock rules, the `DOCKING` submode, D-39, D-43), the action contract, `mux/docking` and its
priority, the common telemetry.

**Conflicts with the constitution and the sequencer:** none beyond the limit above. Art. I holds (topics declared, no
wildcard); Art. II holds; Art. III.2 and III.3 are checked by `dock_strategy_check` (lifecycle nodes only, `mux/docking`
only).

## The undock step and the existing requirements (D-43)

- **Sequence.** `start` (or CHARGING ending in CLEANING) while docked: mode CLEANING, submode `DOCKING` (reason `undock`),
  `UndockRobot`, then NONE, then `cover_room`. The 001-R06 rule "mode CLEANING sends `cover_room` within 0.5 s" gains the
  exception "while docked, after the undock result" (amendment A3).
- **Early CHARGING flip.** IA368II reports CHARGING from 0.4 m, so a robot that only reached 0.4 m is not docked and has
  nothing to undock; the supervisor's docked flag comes from `start_docked` and the `DockRobot` success (012-R58), not from the mode. A mode
  CLEANING while the dock goal still runs cancels it (012-R52); if the robot is not docked, the supervisor then sends
  `cover_room` as before. If it is still docked (return goal after an unfinished undock), it undocks first (012-R58). The dock plugin reads no battery state, so `UndockRobot` is not held up (012-R16, conformance
  C13b).
- **Leaving CHARGED.** After a charge with the stop latch, CHARGED waits for an external `start`; that `start` takes the
  same undock-then-cover path. Without the latch CHARGING ends in CLEANING directly, the same path.
- **Escape.** An escape never plans from the dock; a `StuckEvent` while undocking is a failed attempt (012-R59).
- **Amendments to list (architect follow-up, A3):** 001-R06 (exception above); 001-R21 and the plan rows (R50 to R59);
  005-R30 (**rewritten**: the dock request is retried indefinitely with `dock_retry_period_s`, `DOCK_REQUEST_FAILED` after 3 unanswered and every further 3, `DOCK_REQUEST_OK` on the flip, as 012-R64; this supersedes both the "no resend" text and the merged "up to 3 times"; the dock-when-idle rule ends with docked, and the next cycle starts with an undock); spec 003 exploration
  (`explore_on_start`) also waits for the undock result; the `Notification` registry gains `UNDOCK_FAILED`;
  `Submode` `DOCKING` covers both directions.

## Contract needs

On `feat/dock`, `topics.yaml` and `interfaces.md` carry the spec 012 entries; where the list below differs from them, the
contract files are authoritative. Everything is `since: "012"`. **No `.action` of ours is needed** (revision 2): the types are Nav2's.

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
- `topics`: `/myRobot/telemetry/docking_server` (`DiagnosticArray`, owner `dock_monitor`, 1 Hz; keys `active`, `state`, `goals_total`, `goals_succeeded`, `goals_failed`, `last_error_code`, `last_error_msg`, `strategy`), replacing the per-strategy telemetry.
- Launch arguments `dock_strategy` and `beacon` (no `dock_params_file`); the manifests live in `vacuum_dock/strategies/`, not in the contract.
- `lifecycle`: `lifecycle_manager_core` gains `dock_pose_estimator` (opennav only) and `dock_monitor`; `lifecycle_manager_nav` gains `docking_server` (appended by the
  launch, only when the strategy is not `ia368ii`).
- `parameters.docking_server` (the stock node's parameters we set, values above: `enable_stamped_cmd_vel`, `odom_topic`,
  `fixed_frame`, `base_frame`, `controller.*` caps, timeouts, `max_retries`, `dock_plugins`, `beacon_dock.*`,
  `docks`), marked "third-party, set by `opennav_docking.yaml`".
- `parameters.dock_pose_estimator`: `rate_hz` (10.0), `signal_timeout_s` (0.6), `no_beam_policy` (`prior`), `strength_topic`,
  `angle_topic`, `base_frame` (`base_link`), `telemetry_rate_hz` (1.0), and the `dock.*` keys handed by
  the launch.
- `parameters.dock_profile` (new group, validated by 011-R02 as amended): the `dock.*` keys of the table above.
- `parameters.supervisor`: `dock_goal_enabled` (true, set by the launch from the strategy manifest; false only for `ia368ii`), `dock_server_wait_s` (10.0), `dock_retry_period_s` (30.0), `dock_request_failed_every` (3), `dock_id` (`home_dock`), `dock_max_attempts` (2),
  `dock_retry_delay_s` (3.0), `dock_feedback_stale_s` (10.0), `dock_action` (`/myRobot/dock`), `undock_action`
  (`/myRobot/undock`), `start_docked` (false; true in the simulator launch), `undock_max_attempts` (2), `undock_retry_delay_s` (3.0), `undock_timeout_s` (60.0 times `sim_slowdown`).
- `parameters.skeleton_launch` and `parameters.dock_launch`: `dock_strategy` (`opennav`), `beacon` (`sim`).
- `parameters.sim_bridge`: node `my_robot_charging_base_node` with `rate_hz` and the `dock.*` signal keys;
  `parameters.sim_bridges_launch` starts it only with `beacon:=sim`.

**`interfaces.md`**

- The `Submode` constant `string DOCKING=DOCKING`.
- Notification registry: `DOCK_REQUEST_OK` (INFO, `supervisor`; `DOCK_REQUEST_FAILED` already exists, its text changes to the explicit form), `DOCKED` (INFO, `supervisor`), `DOCK_FAILED` (ERROR, `supervisor`), `UNDOCK_FAILED` (ERROR, `supervisor`).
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

- **Q-27 (resolved by the owner, 2026-11-29):** the dock request is retried indefinitely (012-R64); `DOCK_REQUEST_FAILED` after 3 unanswered requests and every further 3, `DOCK_REQUEST_OK` on the flip, `dock_retry_period_s` 30 s. The `DockRobot` goal retries stay bounded (012-R53).
- **Q-28 (ros-dev, owner):** wheel gain 0.94 linear and 0.92 angular: compensate in the bridge profile or leave to the
  closed loop? The graceful controller is closed-loop, so the default is to leave it.
- **Q-29 (resolved, A):** the dock pose is in `map`, derived from the measured start pose and yaw (profile table). The `opennav_docking` server uses `fixed_frame: my_robot_odom` (odometry and controller) and the dock database frame `map`; the transform between them is the static identity from 003-R30. **To verify (T1216, T1223):** that the server accepts a dock frame different from `fixed_frame` through that static transform, and that `/myrobot/odom` is expressed in the same frame as the recorded start (not in the world frame), otherwise the derivation changes. **Future work:** a real SLAM `map` frame is not anchored at the start pose, so the dock pose would have to be relearned (for example from the first dock detection); spec 000 section 8 already lists the frame anchoring.
- **Q-30 (answered, PR #84):** beacon protocol and robot facts; exact signal names to read in T1214.
- **Q-31 (sim-operator, ros-dev):** docked strength 0.96 against the 0.95 contact strength (margin 0.01); how `isDocked` of
  the stock plugin decides (unverified): tune `docking_threshold` (0.05) against the pose estimate; the stuck detector's
  reaction to the last approach (`v_linear_min` 0.1 is above its 0.05 floor, but the server stops at the dock).
- **Q-32 (ros-dev):** sign convention: our bridge gives positive angle = dock on the left (R35); the IA368II placeholder
  steers with `-0.5 * angle` (a sink in non-`ia368ii` runs).
- **Q-33 (resolved, D-45):** `opennav` is the default now. Acceptance measurements, recorded in the delivery as validated or not validated with numbers: conformance C01 to C25 green on both distros; 2 of 2 dockings from each of 3 start poses (6 dockings, all must succeed) in the simulator (with the undock before each coverage start; all 6 must succeed). Reporting rule: unmet at 2026-12-03 12:00 means the delivery says so plainly.
- **Q-34 (settled by D-43):** the global planner cannot plan from the docked pose (measured, the pocket is inside the inflation), so every cycle starts with `UndockRobot`; the open part is Q-43.
- **Q-43 (open risk, validation task T1219, not a reason to move the dock):** the dock controller must back the robot out of a pocket 0.59 m wide with about 0.11 m margin per side, driving blind (rear bumper only, no rear sensor), possibly inside the costmap inflation where `use_collision_detection` may refuse. If the real controller cannot do it, tune `undock` tolerances and speeds, turn collision detection off for the undock, or use a fixed-distance reverse (`BackUp`/`DriveOnHeading`-style) behind the same action contract; the dock stays where it is.
- **Q-35 (settled by D-44):** no plugin registry; manifests in `vacuum_dock/strategies/`.
- **Q-36 (sim-operator):** beacon rate at the 0.125 real-time factor; `signal_timeout_s` is wall time.
- **Q-37 (sim-operator):** the dock and cabinets are not respondable: does the laser see them? If not, the costmap lacks the
  pocket walls; decide whether `controller.use_collision_detection` stays on.
- **Q-38 (resolved by the owner, 2026-11-29):** the Kinect stays detectable and `models/myRobot.ttm` is not changed; the dock beacon script answers for any object of the `/myRobot` tree (012-R35). Facts and numbers: `tools/sim_bench/DOCK_SCENE_FACTS.md` on `origin/chore/dock-scene-inspection` (PR #84, head 6977d08); this spec has not read that file and uses the figures the owner gave.
- **Q-39 (ros-dev):** is the external-detection route enough? The implementation uses it with `SimpleNonChargingDock`
  and no C++ plugin (012-R16). If it proves insufficient, the fallback is a C++ `ChargingDock` plugin (two builds, 1.3 and
  1.5 APIs, Art. X.4 justification).
- **Q-40 (resolved, option A):** the default `opennav` `docking_server` runs under `lifecycle_manager_nav` (D-42).
- **Q-41 (sim-operator):** whether the measured docked position (4.100, 5.216) is the TF `base_link` origin or the model
  origin; fixes `dock.sensor_forward_m` and the docked base pose.
- **Q-42 (resolved, A):** no beam means the profile pose is the prior; the beam refines inside the wedge (D-45).

## Open items and validation status

Requirements below are unchanged: an unmet one is recorded here, not weakened.

- **Open behaviour (no requirement ID): a `StuckEvent` during the return dock goal** (after an unfinished undock) still sends `escape` near the
  pocket (`dock_rows.py` `on_stuck`).
- **Test status.** Lyrical full run: 1566 tests, 0 failures, after T1216 (`dock_pose_estimator` on a
  `SingleThreadedExecutor`), T1206 (conformance fake world on its own thread) and T512/T513 (005-R34: cancel sent before
  any log; test fake on its own executor; budget unchanged). Jazzy full run showed 5 failures in `vacuum_bringup`,
  `vacuum_coverage` and `vacuum_mapping` (load-sensitive graph tests, also flaky on `main`); not re-confirmed.
- **Validation status (2026-12-03):** the D-45 simulator acceptance run is **validated with qualifiers**, not unconditionally. It was **Jazzy only**; the walls were made solid at run time by PR #99 (`tools/sim_bench/solid_walls.py`); **doors, furniture and the roof are not solid**; `dock_strategy:=ia368ii` and **Lyrical were never run** in the simulator; ground-truth odometry, free map, `sim_slowdown` 11, one run. Evidence: `tools/sim_bench/DOCKING_SIM_VALIDATION.md` (solid-walls section; earlier sections used permeable walls and prove nothing about walls).
- **Simulator, measured (Jazzy only, stock configuration, solid House walls):** D-45 passed with 5 of 5 docks and 5 of 5
  undocks (one dock needed a retry), supervisor cycles passing, CHARGING flip at about 0.39 m
  (`tools/sim_bench/DOCKING_SIM_VALIDATION.md`, branch `chore/sim-dock-validation`, head `dd546dc`). Zero-beam ratio 0 of 544 is from the permeable-walls run (012-R34 only). Earlier results were
  obtained with permeable walls and prove nothing about walls.
- **Still open:** Lyrical and `dock_strategy:=ia368ii` not run in the simulator; the open behaviour above (`StuckEvent` during the return dock
  goal, not 012-R59); the supervisor ignores stuck events while docked and idle (by design, `dock_rows.py:268-270`); teleop (priority
  100) masks escape (80); the supervisor-driven escape (StuckEvent to Escape goal) was not run in the solid-walls run.
- **012-R05 (C06) is not met by the stock server on deactivation.** Deactivating `docking_server` during staging does not
  cancel its `NavigateToPose` goal; cancelling the dock goal does. `dock_strategy_check` reports FAIL
  (`conformance.KNOWN_STOCK_FINDINGS`). No exemption is recorded; it needs a decision of the owner.

## Definition of done

- 012-R01 to R26, R30 to R35, R70 to R74, R41, R50 to R61 and R84 to R86 tested; conformance C01 to C26 green for `stub` and `opennav` on Jazzy and
  Lyrical in Docker.
- The simulator run (R35, R40, R61): dock scene prepared, strength-versus-distance table recorded, the docking result in
  `deploy/measurements/dock-live.md`.
- `opennav` is the default (D-45). The delivery reports, for the conformance run and the simulator docking run, **validated**
  or **not validated** with the numbers (2 of 2 from each of 3 start poses, 6 dockings in all, and C01 to C25 on both distros). If they are not met by
  2026-12-03 12:00, the delivery says so plainly; the default does not change and the failure path of D-45 (bounded
  retries, `DOCK_FAILED`, the robot stays where it is) applies.
