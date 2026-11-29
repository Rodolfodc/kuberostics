# 012: Tasks

`[P]` = can run in parallel with other `[P]` tasks of the same phase. Each task cites the requirements it meets (spec
`spec.md`). A task is done only when the test that verifies the requirement passes. Task IDs T12xx belong to spec 012
(T11xx are spec 011). Nothing here is started: the spec awaits the owner (decisions D-37 to D-41, questions Q-27 to Q-36).
Tests come before the code they test (red first). Contract changes are serialized: T1201 starts only when no other
contract change is in flight.

Critical path: T1201 -> T1203 -> T1206 -> T1207 -> T1208 -> T1211 -> (T1216 -> T1217) -> T1218 -> T1220.
Sim-operator measurements (T1213 to T1215) run in parallel from day 1 and feed the placeholders of the profile.

## Phase 0: decisions and contract (architect)

- [ ] **T1201** Contract batch for spec 012: apply every item of "Contract needs" to `contracts/topics.yaml` and
  `interfaces.md` (action `Dock`, `Submode` `DOCKING`, topics and sinks, `mux/docking` and charging-base owners, lifecycle
  list, parameter groups `dock_server`, `dock_profile`, supervisor, launches, `sim_bridge`), with the contract tests'
  expectations updated in the same change. Owner: architect. Depends on: the owner approving D-37 to D-41 and Q-27;
  no other contract change in flight. (Art. I, 012-R01 to R03, R20 to R22, R30)
- [ ] **T1202** Follow-ups to other specs: record D-37 to D-41 in spec 000 and its spec map; amendment A3 to 001 (R21, the
  cancel row, the plan rows) and to 005 (R30 wording on DOCKING); amend 011-R02 and D-36 (`dock.*` keys); domain-range row
  in spec 000 section 7; `docs/lifecycle-managers.md`; `docs/architecture.md` section for `f6-dock-flow.mmd`. Owner:
  architect. Depends on: T1201 and spec 011 on `main` (or the 011-independent fallback of D-37). (012-R23, R50 to R57)

## Phase 1: interfaces and tests first

- [ ] **T1203** [P] `vacuum_interfaces`: `action/Dock.action` and the `Submode` constant `DOCKING`, equal to
  `interfaces.md` (Art. I.2), build on both distros. Owner: ros-dev. Depends on: T1201. (012-R02)
- [ ] **T1204** [P] Pure toolboxes with their tests first, no ROS imports: `core/geometry.py` (`clamp`, `wrap_pi`,
  `to_dock_frame`, `rotate_toward`), `core/beam_approach.py` (`BeamApproach`, narrowed from the course
  `ApproachBehaviour`), `core/timed_maneuver.py`, `core/progress_watchdog.py`, `core/beacon_filter.py` (staleness and
  "0.0 is no beam", 012-R13), `core/approach_pose.py` and `core/site_check.py` (`check_dock_site`, 012-R41, may use
  `vacuum_grid.GridView`: check its API first). Each class only computes (D-19) and takes a logger callback (D-20).
  Provenance comment per ported file. Owner: ros-dev. Depends on: none (parameters are constructor arguments).
  (012-R12, R13, R14, R41; D-40)
- [ ] **T1205** `DockPhaseMachine` (pure): table-driven tests on the fake world first (every phase and exit of the plan
  table, bounds, `sim_slowdown` scaling), then the code. Owner: ros-dev. Depends on: T1204. (012-R06, R08, R11, R12, R14)
- [ ] **T1206** Conformance suite, written against the contract before any strategy: `dock_world.py` (2D kinematic robot,
  course beam law, TF, mode publisher, fake `NavigateToPose` that can fail or hang) and `test_dock_conformance.py`
  C01 to C22, parametrized by strategy (`DOCK_STRATEGY_UNDER_TEST`). It must be red without a strategy. ROS domain: range
  190-219 of `vacuum_contract_tests`, run serialized with its owner. Owner: ros-dev. Depends on: T1203. (012-R01 to R17, R20
  to R22; Art. IV.2, V)
- [ ] **T1209** [P] Robot profile: `robot_profile.py` `dock_block()` / `DockProfile` (`approach_pose()`,
  `contact_strength()`), `dock.*` keys in `config/robots/myrobot.yaml` (placeholders marked), equality test against
  `parameters.dock_profile` of `topics.yaml`. If spec 011 is not on `main` at the time, the same helper and keys live in
  `vacuum_dock/config/dock.yaml` (D-37 fallback). Owner: ros-dev. Depends on: T1201, spec 011 (T1101 to T1102 area) or the
  fallback. (012-R40 to R42; D-37)
- [ ] **T1210** [P] Beacon bridge: `beacon_core.py` tests first (fake `SimClient`: continuous publication at `rate_hz`,
  0.0 outside the beam and for a missing signal, strength law, sign convention, 012-R33), then
  `my_robot_charging_base_node` (plain node, listed in `docs/lifecycle-managers.md` with the other bridges, D-27) and its
  start in `sim_bridges.launch.py` with `beacon:=sim`. Owner: ros-dev. Depends on: T1209. (012-R30, R31, R33)

## Phase 2: the stub, the supervisor and the launch

- [ ] **T1207** `vacuum_dock` package with `dock_stub` (lifecycle node; accepts a goal, steers nothing; ends with
  `success = true`, `strategy = "stub"` when the fake beam shows contact strength, `NO_BEAM` otherwise), `strategies.yaml`,
  `dock.launch.py` (alone, with the fake world), telemetry. C01 to C20 green on Jazzy and Lyrical in Docker. Owner:
  ros-dev. Depends on: T1203, T1206, T1204. (012-R01 to R05, R09 to R11, R15, R16, R24, R60)
- [ ] **T1208** Supervisor rows, tests first (`SubmodeMachine` table tests with a fake dock client: every row of the
  plan, attempt counter, stale feedback, regression with `dock_goal_enabled` false), then the Dock action client and the
  parameters. Owner: ros-dev. Depends on: T1203. (012-R50 to R57)
- [ ] **T1211** Launch wiring: first read how `skeleton.launch.py` passes the D-04 and D-05 remaps to the IA368II include
  and report whether the `myrobot_server` outputs can be remapped the same way (if not, escalate to the owner, Art. II
  item 3). Then `dock_strategy` and `beacon` arguments, `resolve_dock_strategy` (unit), the remaps, `dock_goal_enabled`,
  `lifecycle_core.yaml` and `node_classification.yaml`, `sim_slowdown` scaling of the dock timeouts; tests C21 and C22.
  Owner: ros-dev. Depends on: T1207, T1208, T1210. (012-R20 to R23)

## Phase 3: simulator (sim-operator; local only, marked, Art. V.3)

- [x] **T1213** [P] Scene inspection of `chore/dock-scene-inspection` (PR #84, `tools/sim_bench/DOCK_SCENE_FACTS.md`): dock placement, beacon facts, `dockingSensor` offset, battery decay 0 and the Kinect occlusion are recorded; owner confirmed the placement 2026-11-29. Still to read there: exact signal names (T1214). Owner: sim-operator. (Q-30, Q-31, Q-38)
  `Evaluation scene3.2_students.ttt` into `.sim/` (local only, not committed), and report the items of the table
  "Dependencies on measurements" of the spec: beacon protocol and signal names, `dockingSensor` pose in our model, model
  `battery` script behaviour, strength at contact (Q-31), update rate. The result is written to
  `deploy/measurements/dock-scene.md` by the orchestrator from the hand-back. Owner: sim-operator. Depends on: none.
  (Q-28, Q-30, Q-31, Q-36)
- [ ] **T1214** `tools/sim_bench/dock_scene_setup.py` and `dock_beacon.lua` (012-R40 to R42): creates the dock on the
  running working copy, runs `check_dock_site` on a saved map when given, saves `.sim/house_dock.ttt`; records the table
  strength versus distance (0.2, 0.5, 1.0, 1.5, 2.0 m on the axis, and 0, 5, 10 degrees off axis, and outside the wedge).
  Owner: sim-operator. The dock model already exists (see plan, placement facts): the script verifies it, installs the beacon script and applies the Q-38 Kinect choice. Depends on: T1209 (the helper), T1204 (`check_dock_site`). (012-R31, R32, R40 to R42, R61)
- [x] **T1215** [P] Wheel gain of `vacuum_sim_bridge`: measured 0.94 linear, 0.92 angular (sim-operator, 2026-11-29). Open: compensation, Q-28. Owner: sim-operator. (Q-28)
  0.5 rad/s turn, compare with the ground-truth pose; report gain and static-friction floor (course turn floor 0.3 rad/s).
  Writes `deploy/measurements/dock-wheel-gain.md` via the orchestrator. Owner: sim-operator. Depends on: none. (Q-28)

## Phase 4: the real strategy

- [ ] **T1216** `dock_navigator` beam phase (`ALIGN`, `BEACON`, `REACQUIRE`, `SETTLE`, `DOCKED`) as a thin lifecycle node
  over `DockPhaseMachine`, params file `dock_navigator.yaml`; conformance C01 to C20 green with the fake world for a start
  already in the beam or at the approach pose (C07 and C08 skipped: no Nav2 phase yet). Owner: ros-dev. Depends on: T1205,
  T1207. (012-R03 to R05, R08 to R14, R16; D-40)
- [ ] **T1217** `dock_navigator` Nav2 phase (`APPROACH_NAV`, `NAV_UNAVAILABLE`, `NAV_FAILED`, cancel on cancel,
  deactivate and shutdown, never both phases at once); C07 and C08 green; `dock.launch.py` runs it with the fake Nav2.
  Owner: ros-dev. Depends on: T1216. (012-R05, R06)
- [ ] **T1218** Live docking run: (a) `dock_strategy:=ia368ii beacon:=sim` (the placeholder controller on the real beam,
  proves the beacon and the remaps; expect a dock only by luck); (b) `dock_strategy:=navigator beacon:=sim` from 3 start
  poses x 5 runs, with Nav2 and the real nodes; per run: success, time in each phase, `StuckEvent` count, final strength,
  any `cmd_vel` fight (the `mux/docking` publisher count), the CHARGING flip distance. Timeouts scaled with `sim_slowdown`.
  Result in `deploy/measurements/dock-live.md` via the orchestrator. Owner: sim-operator. Depends on: T1211, T1214, T1215,
  T1217 (T1216 alone is enough for the first run from inside the beam). (012-R61; Q-31, Q-34, Q-36)
- [ ] **T1219** UNDOCK (conditional on Q-34 or an owner request): `UNDOCK` in `DockPhaseMachine`, supervisor
  `undock_on_start` row, tests; sim check that `cover_room` starts after it. Owner: ros-dev; the sim check: sim-operator.
  Depends on: T1217, T1218. (012-R58)
- [ ] **T1220** Switch the default `dock_strategy` to `navigator` and `beacon` to `sim` (skeleton and docs) only when Q-33
  is met (both conformance runs green on both distros, T1218 passes). Otherwise record `navigator` as experimental.
  Owner: ros-dev; decision: the owner. Depends on: T1218. (012-R20; Art. IV.2)

## Phase 5: closing

- [ ] **T1221** [P] CI: confirm `scripts/test-docker.sh` runs the new package and the conformance suite on both distros
  without a simulator, and that the ROS domain range is respected. Owner: devops. Depends on: T1207. (012-R60; Art. V, X)
- [ ] **T1222** Update `docs/STATUS.md`, `docs/architecture.md`, `docs/lifecycle-managers.md`,
  `docs/diagrams/f6-dock-flow.mmd` (and its render) to what runs; the `CLAUDE.md` state paragraph is updated by the orchestrator (outside the architect paths). Owner: architect.
  Depends on: T1220 (or the documented fallback). (Art. VIII)
- [ ] **T1223** Approach validation with the real controller: from 3 start poses drive Nav2 to the approach pose (4.100, 4.186, facing +pi/2) in front of the pocket, then confirm the beam is hit; record the inflation effect in the 0.59 m pocket and the undock plan from the docked start pose. A failure changes parameters (approach distance, tolerances, Nav2 inflation), not the dock position. Owner: sim-operator. Depends on: T1214, T1217. (Q-34; 012-R50 to R58)
- [ ] **T1224** Q-38: owner decides the Kinect occlusion fix; apply it in `dock_scene_setup.py`. Owner: sim-operator. Depends on: the owner. (Q-38)
