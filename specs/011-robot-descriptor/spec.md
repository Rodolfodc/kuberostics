# 011: Robot descriptor (`robot:=<name>` profiles for myRobot and the Pioneer P3-DX)

Status: draft for review · 2026-11-29 · Depends on: 001-R23 and D-27 (`vacuum_sim_bridge`, `parameters.sim_bridge`),
005 (`coverage_server.robot_radius_m`, Nav2 `robot_radius`) · Used by: 009b (`cloud_sync.robot`, trap `robot` field)

Numbering: the spec map of spec 000 had `010-llm-agent`; the LLM agent moved to `009c` and 010 is retired, so this spec
takes the next free number, **011** (architect default, 2026-11-29; a rename to 010 is a one-line change if the owner
prefers it).

**Priority: lowest** (owner decision 2026-11-29: the second robot model stays in scope, not cut, but after the core
nodes). The primary robot (`myrobot`, the combined `myRobotLaserFixed.ttm`) is the one that runs end to end. The P3-DX
gets a **smoke test only**: sensors arrive, it drives, it stops. No mission, no coverage, no Nav2 validation on it.

## Goal

One launch argument, `robot:=<name>`, selects a per-robot profile file. Model differences live in that file
(configuration); the code reads every robot number from parameters, so a second robot needs a YAML file and a model
build, not a code fork. This spec also lists the two things that are code today and must become configuration first.

## Out of scope

- URDF/xacro descriptions, `robot_state_publisher`. The bridges already publish the static TFs from the profile (D-27).
- Committing `.ttm` models (third-party, `models/README.md`).
- Validating Nav2, coverage, escape or docking on the P3-DX. Its footprint (0.52 x 0.42 m) may not fit every gap of the
  House; that is a finding of the smoke test, not a requirement.
- The stock 2025S2 bridges (`wheel_bridge:=stock`): they have no profile; `robot:=` applies only to `vacuum_sim_bridge`.

## Decisions of this spec

| ID | Status | Decision | Rationale |
|---|---|---|---|
| D-36 | Proposed (architect default, 2026-11-29) | A robot profile is a ROS 2 parameters file `vacuum_sim_bridge/config/robots/<name>.yaml` with one `/**` block holding every key of `parameters.sim_bridge` plus the profile-only key `robot_radius_m`. `robot:=<name>` resolves it; a non-empty `params_file` still overrides it. The launch reads `robot_radius_m` from the file with a pure helper and passes it explicitly to `coverage_server` and to the Nav2 costmaps; no other node receives the whole file. | Reuses the existing `params_file` mechanism of `sim_bridges.launch.py` (the profile is today's `sim_bridge.yaml`); explicit hand-off avoids wildcard keys such as `base_frame` leaking into unrelated nodes. |

## Facts this spec relies on (checked 2026-11-29 in local measurement files, not committed)

| Fact | myRobot (combined model) | P3-DX (`p3_slam_toolbox.ttt`) | Source |
|---|---|---|---|
| Object paths | `/myRobot`, `/myRobot/leftMotor`, `/myRobot/rightMotor`, `/myRobot/kinect/{rgb,depth}`, laser signal `signal.distSignal` on `/myRobot` | **same names**: the P3 in that scene is also called `/myRobot`, same motor names, same Kinect model, same laser script and signal | `.sim/robot_report.txt` §2, §3 |
| Forward axis of the model | local +Y (base_link yaw = model yaw + 90 deg, hard-coded in `odometry_core.py:70`) | local **+X** | `.sim/robot_report.txt`; `src/vacuum_sim_bridge/vacuum_sim_bridge/odometry_core.py` |
| Drive interface | float signals `<h>leftVel` / `<h>rightVel` read by the model script `python_controler` (001-R23) | **no** `python_controler`; the child script `/myRobot/script` calls `sim.setJointTargetVelocity` on both motors every `sysCall_actuation` (Braitenberg obstacle avoidance), so it would overwrite any command | `.sim/p3/p3_scripts.out` |
| Wheel radius / separation | 0.05 m / 0.20 m | 0.0975 m / 0.331 m (wheels at y +-0.1655, x 0.0445 in the model frame) | `.sim/robot_report.txt` |
| Body | footprint radius 0.18 m about the origin | chassis box 0.519 x 0.415 m: circumscribed radius about 0.333 m (computed, not measured) | idem |
| Laser | (0, 0, 0.16) in base_link, 452 beams, -90 to +90.4 deg | model `LaserScanner_2D` at (0.0776, 0, 0.1611) in the model frame, x forward, same 452-beam script | idem |
| Kinect | (0.0983, 0.0141, 0.077), pitched down 15.5 deg | (0.1293, 0.0141, 0.2638), looking +X, pitch **not measured** | idem |
| Scene `dt` | House 0.05 s (the P3 scene uses 0.1 s, irrelevant once the model is loaded into the House) | | idem |

Not verified for the P3-DX: `joint_sign`, the height of the model origin above the floor (`footprint_to_base_z`), the
camera orientation, the speed caps. T1105 measures them; until then `p3dx.yaml` carries marked placeholders.

## Configuration versus code

| Item | Where | Status |
|---|---|---|
| Wheel radius and separation, axle offset, speed caps, `cmd_timeout`, `joint_sign` | profile YAML | configuration today |
| Laser beams, angles, ranges, `laser_xyz`; camera size, intrinsics, pose, flips, near/far | profile YAML | configuration today |
| Frame names, `footprint_to_base_z`, object paths, `scan_signal` | profile YAML | configuration today |
| `robot_radius_m` (coverage, Nav2 costmaps) | profile YAML, handed over by the launch | **new**: the launch helper (011-R05, R06) |
| Drive interface: float signals vs joint target velocity | `drive_mode` in the profile | **code change once** (011-R03) |
| Forward axis of the model (+Y vs +X) | `forward_yaw_offset` in the profile | **code change once** (011-R04): replaces the hard-coded +90 deg |
| Removing the P3 Braitenberg script, swapping in the cheap laser sweep, Kinect render mode | model build (`tools/sim_bench`) | **model work** (011-R08), local `.ttm`, not committed |

## Requirements (EARS)

| ID | Requirement | Verification |
|---|---|---|
| 011-R01 | `sim_bridges.launch.py` and `skeleton.launch.py` shall accept `robot:=<name>` (default `myrobot`). `skeleton.launch.py` does not include `sim_bridges.launch.py`: it starts the `vacuum_sim_bridge` `my_robot_cmd_vel_node` itself (today with `config/sim_bridge.yaml`) and shall pass it the resolved profile instead. Each launch shall resolve `<share>/vacuum_sim_bridge/config/robots/<name>.yaml` and fail at startup with the list of available names when the file does not exist. Where `params_file` is not empty it shall be used instead and `robot` shall only name the robot for logs and for `cloud_sync.robot`. | launch_testing (unknown name fails; both names resolve) |
| 011-R02 | Each profile file shall hold, in one `/**` `ros__parameters` block, every key of `parameters.sim_bridge` of `topics.yaml` and `robot_radius_m`, and no other key. `robots/myrobot.yaml` minus `robot_radius_m` shall equal the defaults of `profile.py` and the existing `config/sim_bridge.yaml` (kept for compatibility, same test; `sim_bridge.yaml` gains `drive_mode` and `forward_yaw_offset` with T1101/T1102). | unit (`robot_profile.py` validation against `topics.yaml`; equality test) |
| 011-R03 | Where `drive_mode` is `joints`, `my_robot_cmd_vel_node` shall write each wheel's speed as a joint target velocity `joint_sign * v_wheel / wheel_radius` (rad/s) on `left_motor_path` and `right_motor_path` every `1 / write_rate_hz` s, with the same caps, split and `cmd_timeout` zeroing as in `signals` mode. Where `drive_mode` is `signals` (default) the behaviour is unchanged (001-R23). | unit (fake sim client) |
| 011-R04 | `my_robot_odometry_node` with `odom_source: ground_truth` shall compute the ROS heading as the model yaw plus `forward_yaw_offset` (default pi/2, the myRobot value; 0 for the P3-DX), instead of the hard-coded pi/2. With the default the output shall be identical to today's. | unit |
| 011-R05 | A pure helper `vacuum_sim_bridge/robot_profile.py` (no ROS imports) shall load a profile file, validate it (011-R02), and return the `sim_bridge` values and `robot_radius_m`. | unit |
| 011-R06 | When `skeleton.launch.py` starts the real `coverage_server`, it shall pass the profile's `robot_radius_m` as its `robot_radius_m`; when it includes `nav.launch.py`, it shall pass it as `robot_radius_m`, and `nav.launch.py` shall write it into `local_costmap` and `global_costmap` `robot_radius` of the rewritten params file (the mechanism of `sim_slowdown`); `robot_radius_m` 0.0 (the default of the launch argument) keeps the files unchanged. | launch_testing (rewritten file holds the value) |
| 011-R07 | `robots/p3dx.yaml` shall set `drive_mode: joints`, `forward_yaw_offset: 0.0`, `wheel_radius: 0.0975`, `wheel_separation: 0.331`, `axle_offset_x: 0.0445`, the laser and camera positions of the facts table converted to base_link, `robot_radius_m: 0.34`, and mark each value not yet measured with a `# PLACEHOLDER (T1105)` comment, replaced by T1107. | inspection + 011-R02 test |
| 011-R08 | Needs simulator: a model build script shall produce `.sim/p3dxLaser.ttm` from `p3_slam_toolbox.ttt`: export `/myRobot`, remove the child script `/myRobot/script`, replace the laser script with `tools/sim_bench/robot_laser_sweep.lua`, set the Kinect render mode to 0, and keep every object path of the profile. | sim (local) + report |
| 011-R09 | Needs simulator: a smoke test `tools/sim_bench/robot_smoke.py --robot <name>` shall bring up the bridges with `robot:=<name>` on the House scene with that model and check, in this order: (a) `/scan` arrives with `scan_num_beams` ranges; (b) one 640x480 `/camera` image arrives; (c) after `/myRobot/cmd_vel` linear 0.2 m/s for 2 s of sim time, `/myrobot/odom` has moved more than 0.1 m forward (+x) with `abs(y)` < 0.05 m and `abs(yaw)` < 0.1 rad; (d) within `cmd_timeout + 0.5` s after the last command the robot stops (odometry moves less than 0.01 m over the next 1 s). It shall pass for `myrobot` and for `p3dx`. | sim (local) + report |
| 011-R10 | The ROS parts (`robot_profile.py`, the two code changes, the launch changes and their tests) shall build and pass on Jazzy and Lyrical (Art. X). CI runs no simulator; R08 and R09 are local and marked as such (Art. V.3). | CI matrix |

## Contract changes (applied in the same commit, Art. I)

- `parameters.sim_bridge`: `drive_mode` (`signals` | `joints`), `forward_yaw_offset`, profile-only key `robot_radius_m`.
- `parameters.sim_bridges_launch`: `robot`; `params_file` default becomes `""` (= the profile of `robot`).
- `parameters.skeleton_launch`: `robot`. `parameters.nav_launch` and `parameters.coverage_launch`: `robot_radius_m`.
- `interfaces.md`, simulator interface: joint target velocity row for `drive_mode: joints`.

## Definition of done

- 011-R01 to R07 and R10 tested; green on Jazzy and Lyrical.
- 011-R08 and R09 run once locally for both robots; results (pass or fail per check, numbers) in
  `deploy/measurements/robot-descriptor-smoke.md` (written from the sim-operator hand-back). A P3-DX failure of (c) or
  (d) is recorded and does not block the course delivery (lowest priority).

## Open questions

- Q-26: the P3-DX speed caps. The real Pioneer goes faster than myRobot; the default profile copies the myRobot caps
  (0.5 m/s, 90 deg/s) so both robots compare on the same limits. Change only if a test needs it.
