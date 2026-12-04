# 012: Tasks (revision 2: `opennav_docking`)

`[P]` = can run in parallel with other `[P]` tasks of the same phase. Each task cites the requirements it meets (spec
`spec.md`). A task is done only when the test that verifies the requirement passes. Task IDs T12xx belong to spec 012.
Implementation is on `feat/dock` (PR #89, draft); the boxes below were not re-checked against it. Open items and the
simulator validation status are at the end of `spec.md`. Tests come before the code they test (red
first). Contract changes are serialized: T1201 starts only when no other contract change is in flight.

Dropped from revision 1 because `opennav_docking` provides them: the approach controller and its toolboxes (`BeamApproach`,
`ProgressWatchdog`, `TimedManeuver`, `rotate_toward`), the phase machine, the signal filter class, the Nav2 phase code, the
`dock_server` wrapper and the `Dock.action`. Estimate after the simplification of D-44: 21 tasks listed, 2 done, 19 open (revision 1 had about 28); ros-dev 10; the new work is packaging, configuration
generation, the estimator and the stock-server integration (T1216).

Critical path: T1201 -> T1206 -> T1226 -> T1227 -> T1208 -> T1211 -> T1216 -> T1219 -> T1218 -> T1228; T1220 (default now) needs only T1211 and T1226. The undock step (T1219) is on the path because coverage cannot start from the dock (D-43). T1225 (images) and the sim-operator
tasks run in parallel from day 1.

## Phase 0: decisions and contract (architect)

- [ ] **T1201** Contract batch for spec 012: every item of "Contract needs" into `contracts/topics.yaml` and `interfaces.md`
  (the two Nav2 actions as third-party types, `Submode` `DOCKING`, topics and sinks, owners of `mux/docking` and
  charging-base, lifecycle lists, parameter groups), with the contract-test expectations in the same change. Owner:
  architect. Depends on: the owner approving D-37 to D-45; no other contract change in flight.
  (Art. I, 012-R01 to R03, R20 to R23, R34)
- [ ] **T1202** Follow-ups to other specs: record D-37 to D-42 in spec 000 and its map; amendment A3 to 001 and 005; amend
  011-R02 and D-36; domain-range row in spec 000 section 7; `docs/lifecycle-managers.md`; `docs/architecture.md`. Owner:
  architect. Depends on: T1201 and spec 011 on `main` (or the D-37 fallback). (012-R23, R50 to R57)

## Phase 1: infrastructure and tests first

- [ ] **T1225** [P] `opennav_docking` in both images: add `opennav_docking` as `exec_depend` (rosdep resolves it to
  `ros-jazzy-opennav-docking` and `ros-lyrical-opennav-docking`, verified), run `scripts/test-docker.sh` for the CI time and
  image size and confirm the new package and the conformance suite run on both distros without a simulator in the ROS domain range 190-219, update the setup table of `CLAUDE.md` through the orchestrator if a package list is tracked. Owner: devops.
  Depends on: none. (012-R60)
- [ ] **T1204** [P] Pure code with tests first: `core/beacon_pose.py` (`BeaconPoseEstimator`, 012-R31, R32),
  `core/dock_config.py` (database entry, staging offset, parameter generation, `sim_slowdown` scaling,
  `resolve_dock_strategy`, 012-R20, R24, R25), `core/site_check.py` (012-R41, may use `vacuum_grid.GridView`: check its API
  first). Each class only computes (D-19) and takes a logger callback (D-20). Owner: ros-dev. Depends on: none (the profile
  arrives as an argument; T1209 provides `DockProfile`).
- [ ] **T1209** [P] Profile (the `dock` pose in `map` derived from the measured start pose and yaw by `world_to_map`, world numbers kept as documentation, Q-29): `robot_profile.py` `dock_block()` / `DockProfile` (`database_entry()`, `staging_offset()`,
  `contact_strength()`), `dock.*` keys in `config/robots/myrobot.yaml` with the owner-confirmed numbers, equality test
  against `parameters.dock_profile`. If spec 011 is not on `main`, the same helper and keys live in
  `vacuum_dock/config/dock.yaml` (D-37 fallback). Owner: ros-dev. Depends on: T1201, spec 011 or the fallback.
  (012-R25, R40 to R42; D-37)
- [ ] **T1206** Conformance suite written against the contract before any strategy: `dock_world.py` (2D kinematic robot,
  course beam law, TF, odometry, battery and mode publisher, fake `NavigateToPose` that can fail or hang) and
  `test_dock_conformance.py` C01 to C25 parametrized by strategy. It must be red without a strategy. ROS domain: range
  190-219 of `vacuum_contract_tests`, serialized with its owner. Owner: ros-dev. Depends on: T1201. (012-R01 to R16, R20 to
  R22, R25; Art. IV.2, V)
- [ ] **T1210** [P] Beacon bridge: `beacon_core.py` tests first (fake `SimClient`: continuous publication, 0.0 outside the
  beam and for a missing signal, strength law, sign convention), then `my_robot_charging_base_node` (plain node, listed in
  `docs/lifecycle-managers.md` with the other bridges) and its start in `sim_bridges.launch.py` with `beacon:=sim`. Owner:
  ros-dev. Depends on: T1209. (012-R34, R35)

## Phase 2: stub, supervisor, launch

- [ ] **T1226** Strategy selection, tests first: `core/strategy.py` (manifest validation with manager `nav` or `core`,
  `available_strategies`, `resolve_strategy`, `StrategyError`, `scaled_params`), the manifests `ia368ii`, `stub`, `opennav`,
  tests in the style of spec 011 `test_robot_profile.py` (unknown name lists the names, invalid manifest names the field).
  Owner: ros-dev. Depends on: T1204, spec 011 code for the style (PR #81). (012-R20, R24, R70, R71)
- [ ] **T1227** `dock_monitor` node (lifecycle, core), the `dock_strategy_check` console script (runs the conformance suite,
  checks that the topics used are in `topics.yaml`), and `dock_stub` (the stub strategy: a lifecycle node `docking_server`
  serving `DockRobot` and `UndockRobot` without moving; succeeds when the fake beam shows contact strength, else error 904);
  `dock.launch.py` starting any strategy with the fake world; `dock_strategy_check stub` green on Jazzy and Lyrical in
  Docker; logs, explicit errors, error fields in the telemetry and the readable check report are part of this task (C21 to C24). Owner: ros-dev. Depends on: T1206, T1226. (012-R01 to R10, R13, R14, R26, R60, R72 to R78)
- [ ] **T1208** Supervisor rows, tests first (`SubmodeMachine` tables with a fake dock client: every row of the plan, attempt
  counter, stale feedback, regression with `dock_goal_enabled` false), then the action clients and parameters. Owner:
  ros-dev. Depends on: T1201. (012-R50 to R58, R64, R79; C25); the dock-request retry of R64 is implemented in the supervisor (the area of PR #86)
- [ ] **T1211** Launch wiring: first read how `skeleton.launch.py` builds `IA368II_REMAPS` and report whether the `myrobot`
  outputs can be remapped per node (if not, escalate, Art. II item 3). Then, using the T1226 helpers (the manager node-name append is a list append in the launch), the `dock_strategy` and `beacon` arguments, the
  remaps, `dock_goal_enabled`, `lifecycle_core.yaml`, `lifecycle_nav.yaml`, `node_classification.yaml`, `sim_slowdown`
  scaling; tests C15 to C17 and C19. Owner: ros-dev. Depends on: T1226, T1227, T1208, T1210, T1204. (012-R20 to R25, R71)

- [ ] **T1306** Bounded re-dock after `DOCK_FAILED` (012-R84, R85, R86; C26). Tests first, in
  `src/vacuum_supervisor/test/test_dock_episodes.py` (pure, fake clock) and `test_supervisor_dock_episodes.py` (node, fake dock
  server); then `DockRows` (episode count, cool-down, `gave_up`), the node timer (same pattern as `start_dock_retry`), the two
  parameters (`dock_redock_cooldown_s`, `dock_max_episodes`) with `dock_redock_cooldown_s` in `DOCK_WALL_CLOCK_PARAMS`, the
  telemetry keys, the `DOCK_GAVE_UP` notification. No new Mode value, no publisher other than the existing `lock_stop` one
  (Art. II, VI). Owner: ros-dev. Depends on: T1219. (012-R53, R57, R84, R85, R86)

## Phase 3: simulator (sim-operator; local only, marked, Art. V.3)

- [x] **T1213** [P] Scene inspection (`chore/dock-scene-inspection`, PR #84, `tools/sim_bench/DOCK_SCENE_FACTS.md`): dock
  placement, beacon facts, sensor offset, battery decay, Kinect occlusion (resolved by 012-R35, Q-38); the owner confirmed the placement 2026-11-29. Still
  to read there: exact signal names. Owner: sim-operator. (Q-30, Q-31)
- [x] **T1215** [P] Wheel gain of `vacuum_sim_bridge`: 0.94 linear, 0.92 angular. Owner: sim-operator. (Q-28)
- [ ] **T1214** `tools/sim_bench/dock_scene_setup.py` and `dock_beacon.lua` (012-R40 to R42): verify the existing dock, install
  the beacon script, apply the beacon rule of 012-R35 (the beam answers for any object of the `/myRobot` tree, strength from poses to the docking sensor front face, Charging flag), save `.sim/house_dock.ttt`; record the strength-versus-distance table (0.2, 0.5,
  1.0, 1.5, 2.0 m on the axis; 0, 5, 10 degrees off axis; outside the wedge). Owner: sim-operator. Depends on: T1209, T1204
  (`check_dock_site`). (012-R35, R40 to R42, R61)

## Phase 4: the stock server

- [ ] **T1216** Integrate the stock `opennav_docking` server in the fake world on both distros: `dock_pose_estimator` node,
  generated parameters, `opennav` strategy in the launch; read by experiment every item of the spec's **unverified** list
  (`isDocked`, `isCharging`, yaw and `staging_x_offset` convention, behaviour without a fresh detection, feedback rate) and
  record them in the spec; C01 to C14 green, or each failing row resolved by configuration, a supervisor rule or a recorded
  exemption. If the external-detection route cannot work, report Q-39 to the owner before writing any C++. Owner: ros-dev.
  Depends on: T1204, T1206, T1227, T1209, T1225. (012-R01 to R16, R30 to R33; D-40)
- [ ] **T1223** Approach validation with the real server and Nav2 in the simulator: from 3 start poses reach the staging pose
  (derived in `map` from world (4.100, 4.216)) in front of the pocket, confirm the beam, check the inflation effect and `use_collision_detection`, and the
  undock plan from the docked start pose. A failure changes parameters (staging distance, tolerances, inflation), not the
  dock position. Owner: sim-operator. Depends on: T1214, T1216. (Q-37, Q-43)
- [ ] **T1218** Live docking run: (a) `dock_strategy:=ia368ii beacon:=sim` (the placeholder controller on the real beam proves
  the beacon and the remaps); (b) `dock_strategy:=opennav beacon:=sim`, 3 start poses x 2 runs, with Nav2 and the real nodes,
  timeouts scaled with `sim_slowdown`; per run: success, error code, time per feedback state, `StuckEvent` count, final
  strength, the `mux/docking` publisher count, the distance at the CHARGING flip. Result in
  `deploy/measurements/dock-live.md` via the orchestrator. Owner: sim-operator. Depends on: T1211, T1214, T1216, T1219, T1223.
  (012-R61; Q-31, Q-36)
- [ ] **T1219** UNDOCK, mandatory (D-43, owner option A): supervisor rows R58 and R59 with tests first (sequence start from
  CHARGED undock then cover; failed undock gives retries, `UNDOCK_FAILED`, no cover goal; `StuckEvent` while undocking;
  docked flag from the `DockRobot` success and `start_docked`), `dock.undock_distance_m` and `pocket_width_m` in the
  profile, conformance C13, C13b and C13c; then the **validation with the real controller in the simulator** of backing out
  of the 0.59 m pocket (about 0.11 m margin per side, blind reverse): record the result, tune tolerances and speeds or
  collision detection (Q-43), never move the dock. Owner: ros-dev; validation: sim-operator. Depends on: T1208, T1216 (the
  rows and tests can start at once, only the validation waits). (012-R12, R58, R59, R62, R63)
- [ ] **T1220** Make `opennav` the default now (D-45): `skeleton.launch.py` and `dock.launch.py` default `dock_strategy:=opennav`
  and `beacon:=sim`, the supervisor `dock_goal_enabled` from the manifest, the implicit-default fallback to `ia368ii` with an
  ERROR log, tests for both (C15, C16, C19) and the existing skeleton and contract tests updated to pass `ia368ii` or a stub
  explicitly where they run without the simulator. Owner: ros-dev. Depends on: T1211, T1226. (012-R20, R21, R55; D-45)
- [ ] **T1228** Acceptance report: run the conformance suite on both distros and the simulator docking run (2 of 2 from each of 3
  start poses, 6 dockings, all must succeed), write `deploy/measurements/dock-acceptance.md` with **validated / not validated** and the numbers; if unmet by
  2026-12-03 12:00 say so plainly in the delivery. Owner: sim-operator (simulator part), ros-dev (conformance), the
  orchestrator writes the file. Depends on: T1218, T1220. (D-45, Q-33)

## Phase 5: closing

- [ ] **T1222** Update `docs/STATUS.md`, `docs/architecture.md`, `docs/lifecycle-managers.md`, `docs/diagrams/f6-dock-flow.mmd`
  (and its render) to what runs; the `CLAUDE.md` state paragraph is updated by the orchestrator (outside the architect
  paths). Owner: architect. Depends on: T1228. (Art. VIII)
