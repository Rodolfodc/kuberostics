# 000: System specification

Status: draft for review · 2026-11-04 · synced with the integration branch (`main_local` at `14e05f7`) on 2026-11-29; what runs today is in `docs/STATUS.md`

This document fixes the system boundaries, the inherited contract and the decisions that apply to all feature
specifications (001 onwards). It does not describe module behaviour in detail; that lives in specifications 002 to 008.

## 1. Context

Differential-drive vacuum robot (about 32 cm) in the *House* scene of CoppeliaSim. Sensors: 2D laser,
RGB-D camera and bumper. The system covers the six modules of the course assignment. The innovation is:

- an escape policy learned by reinforcement learning;
- a cloud service emulated on K3s.

## 2. Actors

| Actor | Interaction |
|---|---|
| User | Teleoperates, clicks goals, edits rooms and schedule, receives notifications. |
| IA368II orchestrator | Decides the operating mode (unchanged). |
| CoppeliaSim | Provides sensors and executes the wheel velocities. |
| Cloud service (optional) | Stores history, retrains the policy and publishes approved weights. |

## 3. Specification map

| Spec | Content | Assignment module |
|---|---|---|
| 001-skeleton | End-to-end integration with stubs | all |
| 002-control | Teleoperation, clicked goal | 1 |
| 003-mapping | Exploration, SLAM, segmentation, labels | 2 |
| 004-recognition | YOLO, 3D position, ontology | 3 |
| 005-coverage-and-escape | Global path, coverage, avoidance, stuck detection, scripted escape | 5 |
| 006-schedule | Manual and autonomous schedule | 4 |
| 007-interface | Map, room editing, notifications | 6 |
| 008-rl-escape | Gymnasium environment, training, validation, implementation swap | 5 (innovation) |
| 009a-offload | Offloading the YOLO detector to K3s, with circuit breaker and local fallback (reference architecture: FogROS2) | 3 + innovation (professor's suggestion) |
| 009b-cloud | Dock sync over MQTT (`cloud_sync`), ingestion, traps, retraining Job, 2D twin, approval, weights download (lowest priority, not cut) | innovation |
| 009c-llm-agent | User complaint → training trap, as validated JSON (no ROS interface; lowest priority, first cut candidate, not cut) | optional |
| 010 | Retired: was `010-llm-agent`, moved to `009c-llm-agent` on 2026-11-29 (part of the cloud cycle). References to "the LLM agent (010)", e.g. in spec 008, mean 009c. | - |
| 011-robot-descriptor | `robot:=<name>` profile files for myRobot (primary) and the Pioneer P3-DX (smoke test only); what is configuration and what is code (lowest priority, not cut) | infrastructure |

## 4. Inherited contract (frozen)

Source: the `IA368II` repository, commit `51a5fa2c816c7ee712c963843e5d747b3ed2a98f`.
The complete machine-readable list is in `contracts/topics.yaml`.

**Orchestrator (`myrobot_bringup`)**

- Managed nodes: `myrobot`, `behaviour_server`, `cleaning_server`, `autodocking_server`,
  `charging_server`, `charged_server`.
- Mode: `/myRobot/behaviour/mode` (`std_msgs/String`), republished every 0.2 s.
  Values: CLEANING, AUTODOCKING, CHARGING, CHARGED, IDLE.
  The IA368II nodes treat any unknown value as IDLE.
- User command: `/myRobot/start_stop` (`myrobot_interfaces/srv/StartStop`, `"start"` or `"stop"`).
- Telemetry: `/myRobot/battery_state`, `/myRobot/charging_base/strengthSignal`,
  `/myRobot/charging_base/relativeAngle`.
- QoS of all topics: depth 1, reliable, volatile.

**2025S2 project (`my_robot_pkg`, reused in modules 2 and 3)**

- Bridge to CoppeliaSim through the ZeroMQ Remote API, in plain (non-lifecycle) nodes.
- Publishes `/scan`, `/camera`, `/camera_depth` and `/myrobot/odom` (lowercase).
- Subscribes to `/cmd_vel`.
- The perception nodes publish `/topologic_map`, `/detections_markers` and `/semantic_map`.

## 5. Architecture decisions

| ID | Decision | Rationale |
|---|---|---|
| D-01 | The top-level modes remain the orchestrator's; the new behaviours are **submodes**, published by the `supervisor` on `/myRobot/behaviour/submode`. | Constitution, Art. II. The IA368II nodes treat an unknown mode as IDLE. Hierarchical state machine (Harel, 1987). |
| D-02 | Behaviours with a result (escape, room coverage, go to a point) are **ROS 2 actions** called by the supervisor. | The mode topic cannot report success or failure; an action has a result, feedback and cancellation. |
| D-03 | Only `twist_mux` publishes on `/myRobot/cmd_vel`, with priorities and a stop lock. | Constitution, Art. VI. Prevents two actuators from commanding the base at the same time. |
| D-04 | The output of the IA368II `cleaning_server` stub is remapped to `/myRobot/legacy/cleaning_cmd_vel`, which no node subscribes to. The node stays up because the IA368II lifecycle manager expects it. | If it went into the mux, even at minimum priority, the stub would spin the robot whenever the real actuators were silent. |
| D-05 | The IA368II `autodocking_server` is remapped to the mux `docking` input. | It is the docking actuator until the docking spec replaces it by name. |
| D-06 | The 2025S2 wheel bridge (`my_robot_cmd_vel_node`) is reused with `/cmd_vel` remapped to `/myRobot/cmd_vel`. | Reuse without code changes. |
| D-07 | Sensor topics keep the 2025S2 names (`/scan`, `/camera`, `/camera_depth`). New modules consume them through a name parameter. | Modules 2 and 3 reuse these nodes unchanged. |
| D-08 | Until the docking spec, the IA368II `myrobot_server` keeps simulating the battery and the base signal. | Keeps the orchestrator cycle working from week 1. Replacing it with a node connected to CoppeliaSim is left for later. |
| D-09 | Two lifecycle managers of our own: `lifecycle_manager_core` (supervisor, stubs, modules) and `lifecycle_manager_optional` (MQTT bridge). The IA368II lifecycle manager stays as configured there. **Amended by Q-09 of spec 005 (decided, conditional, 2026-11-13):** a third manager, `lifecycle_manager_nav` (Nav2 servers), started after the core by the plain `lifecycle_sequencer` (005-R35 to R38, D-26); as built, the sequencer is opt-in (`with_sequencer:=true`) and the optional manager is not launched while it has no nodes (`docs/lifecycle-managers.md`). | Constitution, Art. VII. The absence of an optional node does not block the core. |
| D-10 | IA368II is brought in by `vcs import` from `deps.repos`, pinned by commit. | Reproducibility; its code is neither copied nor edited. |
| D-11 | Measured in task T004 (PR #14; raw outputs in `.sim/*.out`, local artefacts, not committed, cited as evidence): CoppeliaSim 4.10.0, House scene, `dt` = 0.05 s, synchronous stepping over ZeroMQ. **GUI mode** (`SIM_HEADLESS=0`): House alone (117 objects) 35.6 steps/s; House with the full robot (146 objects) 3.6 steps/s (an earlier run 3.5); robot without the Kinect `rgb`/`depth` sensors 20.1 steps/s; with the full robot, dynamics off still gives 2.9 and removing the robot scripts still gives 2.9 to 3.0 (`diag_dynamics.out`, `diag_scripts.out`), while removing the Kinect vision sensors gives 20.4 (`diag_scripts.out`); inference: the Kinect rendering is the dominant cost in GUI mode. **Headless mode** (`SIM_HEADLESS=1` via `tools/sim.sh`): House alone **340.9 steps/s** (2000 steps); robot with the Kinect vision sensors removed **319.3 steps/s** (1000 steps); robot **with** the Kinect: no result (`bench_headless_robot_kinect.out` is empty); the simulator log has a stack trace with a QMutex message (`QMutex: destroying locked mutex`, `.sim/sim-23000.log` line 354). The cause is not established here; the wait time before giving up was reported by the sim-operator and is not in the files. Rule of plan 001 (>= 200 steps/s trains RL in CoppeliaSim, otherwise in the 2D environment): the threshold is **met only for the Kinect-free robot in headless mode** (319.3 steps/s measured); it is never met in GUI mode, nor with the Kinect. Consequence: RL in CoppeliaSim requires a **Kinect-free robot variant** (or a replacement of the Kinect for headless runs). Whether the escape policy needs the Kinect is for spec 008 to decide. **Project-owner decision, to be taken in spec 008 (not decided here): train in CoppeliaSim with a Kinect-free variant, or in the 2D environment with validation in CoppeliaSim.** | Caveats: the Kinect-free headless results were measured once, not repeated, under a host load average of 0.7 to 4, reported by the sim-operator and unverified (not in the files). Parallel simulators remain blocked while all instances share the WebSocket port 23050. **001-R14 (synchronous headless measurement): met only for the Kinect-free robot variant** (the full robot does not run headless); the architect must amend R14/T004 in `specs/001-skeleton` when the PRs touching it land. Movement: in the earlier runs the robot barely moved (0.00 to 0.08 m) because two scripts under `/myRobot` (Lua `controler`, hard-coded -10 deg/s; Python `python_controler`, with a simUI joystick) set both wheel targets in every `sysCall_actuation` and overwrote direct `setJointTargetVelocity` calls. Driven through the float signals (see the Q-01 note 5), the robot moved 0.975 m in 5.0 s of simulation time (about 0.195 m/s; the 0.2 m/s per wheel command is inferred from the logged left joint velocity of -4.00 rad/s via the -v/0.05 relation, and the script of that run is not committed, so it is not reproducible from the repository). The steps/s figures do not depend on this. Not verified: the sign of the wheel target against the direction of travel, and whether the 2025S2 wheel bridge writes these signals. |
| D-12 | The system runs on Jazzy and Lyrical. Each distribution has its own container (`docker/jazzy`, `docker/lyrical`) and CI runs both. | Constitution, Art. X. All third-party dependencies already have a release on both: `navigation2` (1.3.14 / 1.5.3), `slam_toolbox` (2.8.5 / 2.10.0), `twist_mux` (4.5.0 / 4.5.1), `teleop_twist_keyboard`, `rmw_cyclonedds`, `rmw_zenoh` and `vision_msgs`. Source: `ros/rosdistro`, 2026-11-05. |
| D-13 | The motion contract is `geometry_msgs/Twist` without a timestamp, as the IA368II base expects. `use_stamped: false` in `twist_mux` and `enable_stamped_cmd_vel: false` in every Nav2 node that publishes velocity are set explicitly. | `twist_mux` 4.5 defaults to `use_stamped = true` on both distributions. Nav2 defaults to `enable_stamped_cmd_vel = false` on Jazzy and `true` on Lyrical. Trusting the defaults would break the base in one case and Nav2 in the other. Closes Q-02. |
| D-14 | CoppeliaSim talks to ROS only through the ZeroMQ Remote API (Python bridge nodes). The simROS2 plugin is not used. | The ZeroMQ bridge does not depend on the ROS distribution. simROS2 would have to be compiled for each distribution and each CoppeliaSim version. The simulator runs on the host and the ROS containers reach it over the network. |
| D-15 | Offloading nodes to the cloud uses native Kubernetes (K3s): one image per distribution, one Deployment and one selector on the robot. FogROS2 (Ichnowski et al., ICRA 2023) and KubeROS (Zhang, Wurll and Hein, ICRA 2023) serve as reference architectures; neither is used as a dependency. | FogROS2 only has a Humble release, creates privileged bare Pods without restart and installs ROS over SSH on every run. Porting it to Jazzy and Lyrical would cost 4 to 7 days. The full port is left as future work, preferably as a contribution to the original repository. |
| D-16 | Detection is split into two nodes: the `detector` (YOLO: RGB image → `vision_msgs/Detection2DArray` in the camera frame, copying the image `header`) and the `projector` (always on the robot: 2D detection + depth + TF at the photo timestamp → 3D position on the map). | Only the compressed RGB image goes up to the cloud; depth and TF stay on the robot. The copied `header` is the timestamp echo. The `projector` queries TF at the photo instant and keeps the `/detections_markers` output that the 2025S2 semantic node consumes, which stays unchanged. |
| D-17 | `StuckEvent.pose` uses `geometry_msgs/Pose`, not `Pose2D`. | `Pose2D` exists in Jazzy and was removed in Lyrical (checked in `geometry_msgs/msg` on both images, 2026-11-06). Art. X requires the same contract on both. The robot is planar: z = 0 and the yaw comes from the quaternion. |
| D-18 | The code is modular and follows good practices: pure logic in Python modules without ROS, thin ROS nodes that only wire the logic to topics, and dependencies injected by the caller. | Makes testing without the simulator easy (Art. V) and modules swappable (Art. III). |
| D-19 | Reusable components (controllers, filters, planners, detectors) are toolboxes: the class only does its computation, without publishing, reading topics or holding policy. Whoever invokes it decides configuration, limits, when to call and what to do with the result. | The caller knows the context (map, mode, safety) and the class stays testable and reusable. Style example: a `PID` that only computes `u` from error and `dt`. |
| D-20 | Every node and module logs and emits telemetry whenever possible: `rclpy` logger with levels, state transitions and events (stuck, escape, lock) always logged, and periodic metrics on `/myRobot/telemetry/<node>` or `diagnostic_msgs/DiagnosticArray`. Pure logic receives a logger and/or a metrics callback and does not import ROS. | Without this there is no way to debug in the simulator, measure D-11 or feed the training (spec 008). |
| D-21 | All repository text is in English: documentation, comments, docstrings, commit messages, spec directory names and file names. The third-party orchestrator is referred to by its repository name, `IA368II`, never by its author's name. | A single language keeps the repository consistent and accessible to external contributors (public repository). |
| D-22 | The stop lock is made effective by a `stop_guard` actuator: while `/myRobot/mux/lock_stop` is true it publishes a zero `Twist` at 10 Hz on `/myRobot/mux/stop` (priority 250); the `twist_mux` lock has priority 200. `twist_mux` stays the sole publisher on `/myRobot/cmd_vel`. | `twist_mux` publishes nothing while locked (verified on the real node, `tools/probes/mux_lock_probe.sh`), so the base would keep its last command. See `docs/stop-guard.md`. Closes Q-08. |
| D-23 | Odometry source (decided by the project owner, 2026-11-13). **Summary, amended by the architect; the authoritative text is D-23 in `specs/003-mapping/spec.md`.** The default odometry is the simulator pose published by the 2025S2 bridge on `/myrobot/odom` (`odom_source:=sim`). A thin node, `odom_tf_bridge`, turns it into the odometry TF if the 2025S2 node does not already broadcast it (Q-14 of spec 003). As built (D-27): the frame is `my_robot_odom` (not `odom`, 003-R01), the `vacuum_sim_bridge` odometry node broadcasts `my_robot_odom -> base_footprint`, and `odom_tf_bridge` is not implemented. Laser odometry (`rf2o`, `odom_source:=laser`) is selectable by launch and is a cut candidate. | `rf2o_laser_odometry` has no rosdistro entry on Jazzy or Lyrical; ground truth is deterministic (reproducible measurements, spec 008). Limit: no drift, so simulated map quality is optimistic. Full rationale and the unverified items in spec 003. Closes Q-03. |
| D-24 | Coverage motion goes through Nav2 (decided by the project owner, 2026-11-13). **Summary, amended by the architect; the authoritative text is D-24 in `specs/005-coverage-and-escape/spec.md`.** `coverage_server` plans lanes and sends `NavigateToPose` goals on `/navigate_to_pose`; Nav2 `controller_server` is the only coverage actuator and publishes on `/myRobot/mux/nav` (priority 60). `coverage_server` publishes no `Twist`; `/myRobot/mux/coverage` (priority 50) is `reserved` without an owner and only the stub publishes there (Q-10). Consequences: (a) the motion chain changes, applied in *Motion chain* below; (b) the Nav2 bring-up spike T510 moves as early as possible in the schedule; (c) the per-waypoint timeout (005-R20), the cancel of the Nav2 goal on deactivate and shutdown (005-R31) and the supervisor watchdog for a crashed server (005-R34) are mandatory. | Reuses the global planner and the local costmap for avoidance instead of writing a follower. Art. III.3 and III.4 hold: the actuator is `controller_server`; `coverage_server` only computes and sends goals. `docs/diagrams/a2-control-and-motion.mmd` shows the chain. |
| D-25 (proposed, spec 005) | Escape priority (80) stays above navigation (60) and coverage (50); the supervisor cancels `cover_room` before sending `escape` (001-R07), so the priorities are only the safety net. | Art. VI.1, D-03. Awaiting the project owner. |
| D-26 | Criterion for lifecycle versus plain node (decided by the project owner, 2026-11-14; full text and rationale in `specs/005-coverage-and-escape/spec.md`, copied here by the architect). Art. III.2 is not absolute law. A node is a `LifecycleNode` under a lifecycle manager when it holds resources or state that a manager must configure, activate, deactivate or clean up: drivers and device handles, publishers that must stop on deactivation, timers, action servers with goals in flight, Nav2 servers. A node may be a plain node when it has no controllable state: it only orchestrates managers (the `lifecycle_sequencer`), is one-shot bootstrap glue, or is a tool. Every plain node is listed with its reason in `docs/lifecycle-managers.md` and `src/vacuum_bringup/config/node_classification.yaml`; third-party plain nodes (`twist_mux`, the wheel bridge, `teleop_twist_keyboard`) stay plain (Art. II). The wording for Art. III.2 is in `docs/constitution-amendment-III2.md`, pending the project owner's edit of the constitution. Closes Q-17 of spec 005. | Art. III.2, D-09. The sequencer manages the managers and has nothing to configure or clean up; forcing it into a lifecycle would need a manager for the manager. |
| D-27 | The 2025S2 CoppeliaSim bridges are replaced by same-name nodes of our own package `vacuum_sim_bridge` (`my_robot_scan_node`, `my_robot_vision_node`, `my_robot_cmd_vel_node`, `my_robot_odometry_node`), built for the combined model `myRobotLaser.ttm` (Art. II, adaptation 3: same-name replacement honouring the contract). They keep the 2025S2 topic names, types and QoS (`/scan`, `/camera`, `/camera_depth`, `/myrobot/odom`, subscription `/cmd_vel` remapped to `/myRobot/cmd_vel`), stay plain nodes (**proposed D-26 exception, awaiting the project owner**: drop-in for plain third-party nodes, although they hold a ZeroMQ connection; listed in `docs/lifecycle-managers.md`), and every robot number is a parameter (`parameters.sim_bridge` in `topics.yaml`). The simulator signals they use are fixed by 001-R23 and `interfaces.md`. A launch starts either these bridges or the stock ones, never both. Supersedes the "without code changes" part of D-06 for the combined model; D-06 still holds for the stock model. | The stock bridges do not match the combined model (laser as `distSignal`, wheel signals cleared after each actuation, image flips) and the IA368II/2025S2 code is read-only. The replacement wheel bridge has its own command timeout (`cmd_timeout`, 0.5 s), which answers Q-01 note 4 for it. |
| D-28 | `/myRobot/mux/lock_stop` is **not latched**: QoS stays `ia368ii` (reliable, volatile, depth 1), the supervisor republishes the current value, `true` or `false`, at `publish_rate_hz` (5 Hz), and the supervisor is its **only** publisher (`max_publishers: 1`, owner `supervisor`, checked by the contract test). | (1) The `twist_mux` lock has `timeout: 0.0`, so it holds the last value received and needs no heartbeat; periodic republication already covers a late-joining `twist_mux` or `stop_guard` within 0.2 s (`docs/stop-guard.md`). (2) A `transient_local` publisher would add nothing unless every subscriber also requests `transient_local`; whether `twist_mux` 4.5 does is not verified, and the change would touch the supervisor, `stop_guard` and the contract test for no gain. (3) A second publisher could release the lock with `false`, bypassing `/myRobot/supervisor/reset` (001-R22, Art. VI); one publisher makes the release path unique and testable. No code change: the supervisor already behaves this way (`supervisor_node.py`, periodic tick). |

| D-29 (**proposed**, spec 008, PR #55, branch `docs/spec-008-rl`, not on the integration branch) | The escape policy is trained in a 2D Gymnasium environment (`rl/`) calibrated against CoppeliaSim and validated in CoppeliaSim on the T515 poses; not trained in CoppeliaSim. | D-11's 200 steps/s rule is not met by any robot with the laser: one 452-beam sweep costs about 0.22 s of wall time (3.96 steps/s at a sweep per step, GUI mode, `.sim/laser_sweep_bench.out`, local); the 319 steps/s of D-11 was a robot without laser and Kinect. Awaiting the project owner (D-11 leaves the choice to them). |
| D-30 (**proposed**, spec 008, PR #55) | The policy replaces only the primary phase of the escape within `primary_budget_s`; then the same deterministic fallback of `EscapeScript` runs (005-R11); the budgets of 005-R10 to R12 do not change. | Art. VI.3 (deterministic fallback). Awaiting the project owner. |
| D-31 (**proposed, implemented**, spec 008, PR #55; owner confirmation of D-29 to D-31 still pending) | Observation builder, action table and inference live in one pure-Python module, `vacuum_coverage/core/escape_policy.py` (numpy, no ROS, no torch), owned by ros-dev and imported (not copied) by `rl/`. | One implementation of the observation for training and run time. As built: the module (PR #62) is wired into `escape_server` by PR #77 (`strategy` and `policy_path` parameters, `PolicyHolder`, `PolicyEscapeSession`), with pytest, node and launch tests. The default strategy stays `scripted`; `policy` is opt-in. **Not run in the simulator with a trained policy**, and no candidate has passed 008-R23 strictly. |

| D-32 (**proposed, implemented on the escape_server side**, spec 009b; not re-confirmed by the owner) | `cloud_sync` hands new weights to `escape_server` only as a file at `policy_path` (atomic rename, `.sha256` sidecar); no reload service or topic. `escape_server`'s CHARGED load gate (008-R16) does the loading. | 008-R16 already re-checks the file in CHARGED and keeps the old weights on a rejected file; no new contract entry, and 009b does not wait for spec 008. Architect default, 2026-11-29. As built: the CHARGED load gate is in `escape_server` (PR #77) and `cloud_sync` writes the file; the full chain was exercised only at library level (T937, partial). |
| D-33 (**proposed**, spec 009b) | The digital twin is the 2D evaluation of spec 008 on held-out traps, run as a Kubernetes Job; its pass flag (008-R23 rule) gates approval. A CoppeliaSim twin is future work. | D-11, D-29: no laser robot runs headless in CoppeliaSim at a useful rate. |
| D-34 (**proposed**, spec 009b) | Stuck events and traps cross the robot/cloud boundary as JSON validated by committed JSON Schemas (`contracts/schemas/`); the trap generator and the LLM agent emit the same trap schema. | Art. I for non-ROS interfaces; one validator for both producers. |
| D-35 (**proposed**, spec 009c) | The LLM agent has no ROS interface: a cloud-side service with a pure `TrapParser` and an injected backend (`bedrock`, `openai_compatible` for a local model, `fixture` for CI); its only output is a trap validated against the shared schema (D-34). | Out of the safety path by construction (Art. VI); CI needs no model or network. |
| D-36 (**proposed**, spec 011) | A robot profile is `vacuum_sim_bridge/config/robots/<name>.yaml` (every `sim_bridge` key plus `robot_radius_m`), selected by `robot:=<name>`; the launch hands `robot_radius_m` explicitly to `coverage_server` and the Nav2 costmaps. Two code changes make the P3-DX pure configuration: `drive_mode` (signals or joint velocities) and `forward_yaw_offset` (replaces the hard-coded +90 deg). | Model differences stay in configuration (owner request, 2026-11-24); reuses the existing `params_file` mechanism of D-27. |

D-23, D-24 and D-25 are copied from specs 003 and 005 (contract batch 2). D-09 is amended above (Q-09). D-29 to D-31 are
recorded here as proposals (D-31 is implemented, see its row); owner confirmation is pending.

**Follow-ups of spec 008 (from its own "Follow-ups outside this change", not done):** (1) once the owner confirms D-29,
record D-29 to D-31 as decided and amend the D-11 text with the laser figures; (2) the diagrams of the cloud cycle and
the dock sync show a separate node `escape_rl`; with D-31 it is `escape_server` with `strategy: policy` (applied to
`docs/diagrams/a4-cloud-async-cycle.mmd` and `f5-dock-sync.mmd` on 2026-11-29, marked proposed); (3) the `CLAUDE.md`
setup table needs `rl/requirements.txt` and the training image (devops T803 of spec 008), outside the architect's paths.
**The RL work (spec 008 training and evaluation) is done personally by the project owner; agents do not start spec 008
training** (rl-trainer stays idle unless the owner asks). RL is third in the cut order (Art. IX.3): if it is late, the
scripted escape stays the default.

### Motion chain (after D-24 and D-27)

`behaviour_server` (IA368II, mode every 0.2 s) -> `supervisor` (submode) -> actions `CoverRoom` / `Escape` on `coverage_server` / `escape_server`. `coverage_server` sends `NavigateToPose` goals to Nav2; `controller_server` publishes on `/myRobot/mux/nav` (60). `escape_server` publishes on `/myRobot/mux/escape` (80). Other inputs: `mux/teleop` (100), `mux/docking` (40, IA368II `autodocking_server`, D-05), `mux/coverage` (50, reserved, stub only), `mux/stop` (250, `stop_guard`, D-22) and the lock `mux/lock_stop` (200, `supervisor`, D-28). `twist_mux` -> `/myRobot/cmd_vel` (sole publisher, D-03) -> wheel bridge `my_robot_cmd_vel_node` (`/cmd_vel` remapped, D-06; the `vacuum_sim_bridge` replacement for the combined model, D-27) -> CoppeliaSim. `stuck_detector` sends `StuckEvent` to the supervisor.

## 6. Open questions

- ~~Q-01~~: closed by D-11 and the answer below (T004/T016; measured on CoppeliaSim 4.10.0 with the House scene and `models/myRobot.ttm`; raw outputs in `.sim/inspect_house.out` and `.sim/robot_objects.out`).
  - Version: CoppeliaSim 4.10.0 (host). The *House* scene has **no robot**; the robot is loaded from `models/myRobot.ttm` (exported from the 2025S2 `pega_banana.ttt`) and appears as `/myRobot`.
  - House (117 objects): root `/house`; room dummies `/house/{bedroom, corridor, entrance_ramp, toilet, entrance, livingroom, diningroom, bathroom, backyard, kitchen}`; `/house/walls`, `/house/floor`, `/house/roof`, `/ResizableFloorLarge`; the furniture list is in `.sim/inspect_house.out`.
  - Doors (joints): `/house/door_{backyard_diningroom, bathroom_corridor, entrance_ramp_corridor, bedroom_corridor, toilet_corridor, livingroom_corridor, entrance_corridor}`; each has a child `.../door` shape.
  - Robot (146 objects with the House): `/myRobot/{leftMotor, rightMotor, leftWheel, rightWheel, Caster}`, `/myRobot/bumper`, `/myRobot/Ground_truth`, `/myRobot/kinect/{rgb, depth, camera_ref, joint, body, glass}`, sensors `proximitySensor`, `poopximity`, `dockingSensor`, `forceSensor`, `battery`, and scripts `controler`, `python_controler`, `odometry`, `encoder`. The names `leftMotor` and `rightMotor` match the 2025S2 scene, so the wheel bridge needs no renaming (the object-name risk in plan 001 does not materialize for the robot).
  - Notes derived from the measurement:
    1. Sim-based tasks in specs 003 and 005 run at about 3.6 steps/s (0.05 s per step) with the full robot, i.e. about 0.18 simulated seconds per wall second; a future wall-time versus sim-time budget must use this factor, so tests against the simulator need sim time or generous wall timeouts. Without the Kinect in GUI mode the factor is about 1.0 (20.1 x 0.05); headless without the Kinect it is about 16 simulated seconds per wall second (319.3 x 0.05 = 15.97; House alone 340.9 x 0.05 = 17.0).
    2. `/myRobot/bumper` exists in the robot model, so a contact signal for stuck/escape (Q-11 in the 005 proposal) can come from the simulator. Whether the 2025S2 bridge publishes it on a ROS topic was not checked.
    3. `/myRobot/Ground_truth` exists (a dummy), a candidate source of the simulator pose, relevant to Q-03. Which pose feeds SLAM stays open (Q-03).
    4. Whether the 2025S2 `my_robot_cmd_vel_node` has its own command timeout (left open by Q-08) was not checked.
    5. Drive interface of the robot model (`.sim/robot_inspect*.out`, `.sim/robot_move.out`): the `python_controler` script reads the float signals `str(robotHandle)+"rightVel"` and `+"leftVel"` (m/s per wheel; cleared after reading, so they must be set at every step), with right = lin + 0.1*rot, left = lin - 0.1*rot, wheel radius 0.05 m, L 0.2, target velocity = -v/0.05; the signal `+"Battery"` equal to 0 forces the wheels to zero. The scripts `controler` and `python_controler` overwrite direct joint-velocity commands. The 2025S2 wheel bridge (`my_robot_cmd_vel_node`) must be checked against this interface (does it write these signals? sign convention? command timeout, see note 4): task for the ros-dev reading it (T302/T503 in the 003/005 proposals, not yet on main). The 0.975 m run (`robot_move.out`) logs only displacement and a left joint velocity of -4.00 rad/s; the commanded 0.2 m/s is inferred from it. Unverified until then.
- ~~Q-02~~: closed by D-13.
- Q-04 (answered partially, T003b, `deploy/measurements/ia368ii-lyrical-jazzy-bringup.md`): *yes for the orchestrator, no for `my_robot_pkg`
  on Lyrical until the logger incompatibility is handled under Art. II.* Pin `51a5fa2c`, Docker, no simulator:
  the three packages (`myrobot_interfaces`, `myrobot_bringup`, `my_robot_pkg`) build on Jazzy and Lyrical; the upstream
  `bringup.launch.py` brings up six nodes plus `lifecycle_manager`, all active and mode `CHARGED`, on both. Of the 11
  `my_robot_pkg` executables, still alive after 10 s: 4 on Jazzy and 0 on Lyrical. Lyrical-only cause: `RcutilsLogger.warn`
  was removed (`warning` replaces it); 38 call sites in 8 files. It is the *only* distro difference and explains only two
  executables: `my_robot_detection_node` and `my_robot_semantic_segmentation_node` (kept unchanged by D-16), which run on
  Jazzy and crash on Lyrical. The others die from missing runtime dependencies, on both distros: `cartographer` and
  `explorer` for `scipy`, the rest for `coppeliasim_zmqremoteapi_client` (four nodes), the `slam_toolbox` Python module
  and `skimage`; `scipy` and `ultralytics` exist in Jazzy `desktop-full` and not in `ros-base` (an image difference).
  Controlled run of the T003b report (Jazzy on `ros-base`, same flavour as Lyrical): 2 of 11 alive on Jazzy
  (`detection`, `semantic_segmentation`) against 0 on Lyrical, which isolates `.warn`. The `rf2o_laser_odometry` rosdep key
  is unresolved on Lyrical, and on Jazzy in the first run but resolved in the re-run (rosdep index changed between runs), so
  it is a Lyrical gap (tied to Q-03). Limits: no simulator, "alive for 10 s" is not "correct", no `colcon test`, Nav2/SLAM launch
  files not run, wheel bridge not started. Still open: the fix under Art. II (wrapper that restores the logger method in our
  own package, or a same-name replacement node, T024) and tracking the runtime dependencies (T025).
  Reviewer input (PR #17): a same-name replacement node is not recommended (400+ lines copied, drift from upstream,
  contradicts D-16); targeted inheritance does not work because the call is `self.get_logger()` on the `Node` base class.
  **Proposed decision for the project owner (draft; D-number to be assigned at merge, Art. II interpretation, not in
  the constitution):** *Logger-compatibility shim.* A small launcher executable in a `vacuum_*` package runs, in the process
  of each upstream node, `if not hasattr(RcutilsLogger, "warn"): RcutilsLogger.warn = RcutilsLogger.warning` and then
  the upstream entry point. Conditions: a no-op when `warn` exists (Jazzy); no upstream file or pin changes; no
  `BehaviourManager` subclass and no `Mode` extension; pytest plus launch test; recorded as an explicit decision, because it
  is not literally on the ordered adaptation list (closest item: launch wrapper) and patches `rclpy` at runtime.
  Alternative to the launcher: a `sitecustomize` on `PYTHONPATH` set by our launch; it patches every Python process on the
  path, including our own nodes, so the launcher is preferable. Option 0: do nothing and use only the orchestrator
  (`myrobot_bringup`) on Lyrical, which keeps Art. II untouched but leaves `my_robot_pkg` (and D-16's semantic node) on
  Jazzy only, which conflicts with Art. X unless the owner accepts that.
  Follow-up tasks T024 to T028 are *proposed, to be added to `specs/001-skeleton/tasks.md` (and 003/005 where they
  belong) by a later architect change*; they are not defined in any task list yet: T024 shim (ros-dev), T025 rosdep
  `exec_depend`s in our own package (ros-dev), T026 pinned pip requirements in `docker/jazzy` and `docker/lyrical` (devops),
  T027 `rf2o` source build or another odometry source (architect and devops, Q-03), T028 `ultralytics` policy on Python 3.14
  (architect and devops, Q-05, D-16).
- Q-05: pip dependencies on Python 3.14, used on Lyrical: `torch`, `ultralytics` and `stable-baselines3`.
  If any of them has no wheel, RL training runs in a Python environment separate from ROS, and only inference goes into the node.
- Q-06: robot ↔ cloud transport. Two options:
  - (a) `rmw_zenoh` across the whole graph, with the robot router connected to the cluster router (0.2.13 on Jazzy, 0.10.8 on Lyrical);
  - (b) `zenoh-bridge-ros2dds` (1.9.0), keeping the local graph on DDS with CycloneDDS and an explicit topic allow-list for what goes up.

  Neither implements the *Deadline* and *Liveliness* QoS events the way we need. Spec 009a therefore implements age, heartbeat and thresholds in the application, independently of the transport.
  Decide after measuring both in week 3.

  **Status: recommendation recorded, awaiting the project owner** (not closed; on 2026-11-29 the owner leans to the bridge,
  `zenoh-bridge-ros2dds`, but has not decided). Source:
  `deploy/measurements/robot-cloud-transport-benchmark.md` (T902), measured 2026-11-13 on **Lyrical only**, same host
  (local k3d cluster, robot in a container on the same Docker network), `rmw_zenoh` 0.10.6 and `zenoh-bridge-ros2dds`
  1.10.2 (the versions in the options above were not re-verified). 640x480 JPEG at 2 Hz, 607 replies per cell, all rows
  with linear-interpolation percentiles (`transport-benchmark/stats.md`). RTT in ms:

  | link | transport | p50 | p99 |
  |---|---|---|---|
  | lan (no impairment) | `rmw_zenoh` | 4.04 | 4.66 |
  | lan | bridge | 5.15 | 5.88 |
  | wan (netem 20 ms +/- 5 ms, 1 % loss, uplink only) | `rmw_zenoh` | **150** | **366** |
  | wan | bridge | **393** | **566** |

  Facts: `rmw_zenoh` is better on RTT on the lossy link (p50 150 vs 393 ms, p99 366 vs 566 ms); on the clean link
  they are equivalent. No loss or reordering in any run. **Recommendation: the bridge, for structural reasons, not
  latency:** its allow-list enforces 009a-R03/R19 by construction (configured, not negatively tested); the motion
  loop stays on DDS, so `twist_mux`, `stop_guard` and the wheel bridge do not change RMW (Art. VI); one bridge binary
  serves both distros, while `rmw_zenoh` is 0.2.x on Jazzy and 0.10.x on Lyrical (Art. X). **Risk against it:** the
  bridge p99 on the lossy link (0.57 s) is above `close_threshold_s` (0.5 s): 6.9 % of its replies exceed 0.5 s, and
  190 of 602 sliding windows of 6 replies (31.6 %, the 3 s `stable_window_s` at 2 Hz) contain at least one, so about a
  third of the recovery windows would fail and send the selector back to OPEN (009a-R10); `rmw_zenoh` has none. Before
  inference time, the bridge p99 is also near `max_age_s` (0.67 s). **Not measured:** Jazzy, a real Wi-Fi link, CPU of
  each transport, and detector inference time (T919 to T921 in spec 009a; T919 has only its script prepared). If the
  owner accepts the bridge, either the selector thresholds are re-tuned for it or the risk is accepted; if the real
  link is as lossy as the netem model, `rmw_zenoh` with an ACL for R03 is the alternative. The cloud code
  (`infra/`, `deploy/k8s/`) defaults to the bridge as an **assumption** until the owner decides.

  **Inconsistency for the owner (not decided here, 2026-12-03):** `deploy/bridge/README.md` (line 3, "Q-06 is decided: `zenoh-bridge-ros2dds`") and `compose.yaml` (line 2, "Q-06 is decided") state the decision as made, while this spec and the recommendation above say it awaits the owner. Either the owner confirms the bridge, and this entry, the two files and spec 009a are aligned to "decided", or those two comments are reworded to "assumption". The risk above (bridge p99 on the lossy link above `close_threshold_s`) is unresolved either way.

  Local offload chaos run (`deploy/measurements/local-offload-chaos.md`, T913, 2026-11-27): **Jazzy only**, one machine
  (local k3d cluster, no remote cloud), bridge transport (the assumption above), `yolo11n` in the cloud Pod on CPU (`yolo11x`
  took about 1.0 to 1.4 s per frame on CPU and the breaker never closed), synthetic camera at 2 Hz, projector not in
  the run, 5 Pod kills. Time to OPEN (fallback to local): 1.66, 1.47, 1.47, **2.52**, 1.48 s against the 009a-R15 bound
  `open_threshold_s + 0.5 s` = 2.0 s, so **009a-R15 is NOT met** (kill 4 exceeded it by 0.52 s). The other half of
  R15 ("the orchestrator mode shall not change") is **not verified**: no mode publisher ran. 009a-R16: CLOSED after every
  restart (34.2 to 35.5 s after the kill, 2.4 to 3.0 s after the Pod was ready), 0 stamp violations over 590 output
  detections. There is no Kubernetes `readinessProbe`; readiness is judged at the application layer by the selector
  (HALF_OPEN to CLOSED after `stable_window_s`). Lyrical not run (no Lyrical detector image was built), so 009a-R18 is
  open (T914).
- Q-07 (future): robot ↔ cloud communication protocol, that is, format, versioning, authentication and the policy of what goes up and when. Out of scope for the course deadline. Spec 009a defines only the minimum needed.
- ~~Q-03~~: closed by D-23 (simulator pose on `/myrobot/odom` by default, rf2o as a cut candidate).
- ~~Q-08~~: closed by D-22. Still open from it: whether the *stock* 2025S2 `my_robot_cmd_vel_node` has its own command timeout (note 4 under Q-01). The `vacuum_sim_bridge` replacement (D-27) does: `cmd_timeout`, 0.5 s (`src/vacuum_sim_bridge/vacuum_sim_bridge/wheel_core.py`).

## 7. ROS_DOMAIN_ID allocation (single table)

This is the only allocation table; plans and READMEs point here. Every test or tool that brings up a ROS graph sets
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and a `ROS_DOMAIN_ID` from its own range, so parallel runs (two distros,
several agents, CI) do not see each other. Domain 0 is forbidden for tests and tools (it is the default of every
shell). Ranges are inclusive and taken from the code on `main_local` (contract batch 2).

| Range | Owner | Where it is set |
|---|---|---|
| 0 | forbidden for tests and tools | (exception: `deploy/transport-bench/entrypoint.sh` uses 0 inside its own isolated container and Pod network; accepted, not a test) |
| 1-5 | `vacuum_coverage` tests (unit and launch) | `src/vacuum_coverage/test/conftest.py` |
| 6-9 | `vacuum_sim_bridge` tests | `src/vacuum_sim_bridge/test/conftest.py` |
| 10-39 | `vacuum_stubs` | `src/vacuum_stubs/test/conftest.py` |
| 40-69 | `vacuum_safety` | `src/vacuum_safety/test/conftest.py` |
| 70-99 | `vacuum_supervisor` | `src/vacuum_supervisor/test/conftest.py` |
| 100-129 | `vacuum_bringup`, live-graph tests of `skeleton.launch.py` | `src/vacuum_bringup/test/graph_support.py` |
| 130-159 | `vacuum_bringup`, lifecycle sequencer graph tests (005-R38) | `src/vacuum_bringup/test/test_sequencer_graph.py` |
| 160-174 | `vacuum_detection`, per-test domains | `src/vacuum_detection/test/conftest.py` |
| 175-189 | `vacuum_detection`, launch tests | `src/vacuum_detection/test/launch_support.py` |
| 190-219 | `vacuum_contract_tests` (T022 live launch test) | `src/vacuum_contract_tests/vacuum_contract_tests/graph.py` |
| 220-229 | `vacuum_mapping` (proposed; today 220-232) | `src/vacuum_mapping/test/conftest.py` |
| 230-231 | manual tools (proposed): 230 `tools/probes/mux_lock_probe.sh`, 231 `tools/sim_bench/bridge_live_up.sh` and `bridge_live_checks.py` | the scripts |
| 232 | `vacuum_cloud_sync` tests (spec 009b; takes the former spare) | `src/vacuum_cloud_sync/test/conftest.py` (planned) |

Known collisions (to fix by the owners listed in the batch-2 PR): `tools/probes/mux_lock_probe.sh` uses **93** and
the sim-bridge live-check scripts use **77**, both inside the `vacuum_supervisor` range. They run by hand, with
localhost discovery, so a collision needs a supervisor test running at the same moment on the same host; it is still a
collision. The proposal moves them to 230 and 231 by shrinking the `vacuum_mapping` range by three domains (its tests
draw a new domain per test from the range, 10 values are enough).

**The space 1-232 is now fully allocated.** 232 is the highest domain ID that the default DDS port mapping supports on
Linux (port base 7400 + 250 x domain must stay below 65535; ROS 2 concept page "The ROS_DOMAIN_ID", not re-checked in this change; IDs above 101 may also clash with the ephemeral port range,
not verified for our vendors, see plan 001). A new package that brings up a graph shall therefore **share** an existing
range and serialize with its owner (run in the same `colcon test` invocation, never concurrently), and shall add its
row here in the same change. The spare 232 was taken by `vacuum_cloud_sync` (spec 009b); no spare is left.

## 8. Future work (not scheduled)

- **Plan cleaning from the dock with the map already built.** Reuse the saved map so that each cleaning cycle plans its
  coverage with the dock as origin. Needs a stable frame anchored at the dock: today `map -> my_robot_odom` is an identity
  static transform (`map_tf.launch.py map_source:=static`, dead reckoning) and `map_source:=slam` is a placeholder, so the
  map frame moves with the odometry; the odometry drift between cycles must be bounded or corrected (localization on the
  saved map, or re-anchoring at the dock) before a stored plan can be trusted. Related: 003-R06 and 003-R30 (static
  `map -> my_robot_odom` from the recorded start pose), D-23 (ground-truth odometry has no drift in the simulator, so a
  simulator test would not show the problem).
