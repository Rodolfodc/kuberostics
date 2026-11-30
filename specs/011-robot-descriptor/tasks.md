# 011: Tasks

**Priority: lowest** (owner, 2026-11-29: the second robot model stays in scope, after the core nodes). `myrobot` is the
primary robot; the P3-DX is a smoke test. If time runs out, T1105 to T1107 are dropped first and `robots/p3dx.yaml`
stays with its placeholders.

## Tier A: independent, can all start on 2026-11-30

- [ ] **T1101** [P] `drive_mode: joints` in `profile.py`, `sim_client.py` and `cmd_vel_node.py`, with unit tests on the
  fake sim client (signals unchanged; joints writes `joint_sign * v / r` per side, caps, timeout zeroing). Owner:
  ros-dev. Depends on: none. (011-R03, R10)
- [ ] **T1102** [P] `forward_yaw_offset` in `profile.py` and `odometry_core.py`, with a test that the default output equals
  today's and that 0.0 gives the P3 convention. Owner: ros-dev. Depends on: none. (011-R04, R10)
- [ ] **T1103** [P] `robot_profile.py` loader and validator, `config/robots/myrobot.yaml` and `p3dx.yaml` (placeholders
  marked), equality test with `sim_bridge.yaml` and `profile.py`, key-set test against `topics.yaml`; `robot` argument in
  `sim_bridges.launch.py` with the unknown-name failure. Owner: ros-dev. Depends on: none (merge after T1101 and T1102,
  or add their two fields itself; the three touch `profile.py`, so one ros-dev agent should do T1101 to T1103 in a row
  or rebase). (011-R01, R02, R05, R07, R10)
- [ ] **T1105** [P] `tools/sim_bench/build_p3_model.py` -> `.sim/p3dxLaser.ttm`; measure on it `joint_sign`,
  `footprint_to_base_z`, camera orientation and the forward axis; report the numbers in the hand-back. GUI mode, local.
  Owner: sim-operator. Depends on: none (needs `.sim/p3/p3.ttt`, present locally). (011-R08)

## Tier B

- [ ] **T1104** `robot` in `skeleton.launch.py` (the skeleton starts the vacuum `my_robot_cmd_vel_node` directly, not through `sim_bridges.launch.py`: pass it the resolved profile instead of `config/sim_bridge.yaml`); `robot_radius_m` pass-through to `coverage_server` (via
  `coverage.launch.py`) and to `nav.launch.py` (costmap rewrite); launch tests. Owner: ros-dev. Depends on: T1103.
  (011-R01, R06, R10)
- [ ] **T1107** Replace the placeholders of `robots/p3dx.yaml` with the T1105 measurements. Owner: ros-dev. Depends on:
  T1103, T1105. (011-R07)

## Tier C (simulator, local)

- [ ] **T1106** `tools/sim_bench/robot_smoke.py --robot <name>`; run it for `myrobot` (model `myRobotLaserFixed.ttm`) and
  `p3dx` (model `p3dxLaser.ttm`); hand back pass/fail per check with numbers, written into
  `deploy/measurements/robot-descriptor-smoke.md` by the orchestrator's chosen owner. Owner: sim-operator. Depends on:
  T1101, T1102, T1103, T1105 (and T1107 for a meaningful P3 result). (011-R09)

## Schedule (suggested)

| Date | ros-dev | sim-operator |
|---|---|---|
| 2026-11-30 | T1101, T1102 | T1105 |
| 2026-12-01 | T1103 | T1105 report |
| 2026-12-02 | T1104, T1107 | T1106 (myrobot first) |
| 2026-12-03 | fixes | T1106 (p3dx) |
| 2026-12-04 | freeze | freeze |

## Traceability

| Requirement | Tasks |
|---|---|
| 011-R01 | T1103, T1104 |
| 011-R02, R05 | T1103 |
| 011-R03 | T1101 |
| 011-R04 | T1102 |
| 011-R06 | T1104 |
| 011-R07 | T1103, T1107 |
| 011-R08 | T1105 |
| 011-R09 | T1106 |
| 011-R10 | T1101 to T1104 |
