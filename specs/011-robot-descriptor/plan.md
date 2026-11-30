# 011: Plan

## Files

| Path | Change | Owner |
|---|---|---|
| `src/vacuum_sim_bridge/config/robots/myrobot.yaml` | copy of `config/sim_bridge.yaml` (which gains `drive_mode: signals` and `forward_yaw_offset: 1.5707963267948966` with T1101/T1102) plus `robot_radius_m: 0.18` | ros-dev |
| `src/vacuum_sim_bridge/config/robots/p3dx.yaml` | values of 011-R07, placeholders marked | ros-dev |
| `src/vacuum_sim_bridge/vacuum_sim_bridge/profile.py` | two new fields with defaults (`drive_mode`, `forward_yaw_offset`) | ros-dev |
| `src/vacuum_sim_bridge/vacuum_sim_bridge/robot_profile.py` | pure loader and validator (011-R05); reads the allowed keys from `profile_fields()` plus `robot_radius_m`, so the validator and the nodes cannot drift; the contract test compares the same list with `topics.yaml` | ros-dev |
| `src/vacuum_sim_bridge/vacuum_sim_bridge/sim_client.py` | `set_joint_velocities(left_handle, right_handle, wl, wr)` (two `sim.setJointTargetVelocity` calls; same retry and API-error rules as `set_wheel_speeds`) | ros-dev |
| `src/vacuum_sim_bridge/vacuum_sim_bridge/cmd_vel_node.py` | branch on `drive_mode` at configure time (resolve motor handles once in `joints` mode) | ros-dev |
| `src/vacuum_sim_bridge/vacuum_sim_bridge/odometry_core.py` | `GroundTruthOdometry` uses `profile.forward_yaw_offset` | ros-dev |
| `src/vacuum_sim_bridge/launch/sim_bridges.launch.py` | `robot` argument, resolution and error (011-R01) in an `OpaqueFunction` | ros-dev |
| `src/vacuum_bringup/launch/skeleton.launch.py`, `nav.launch.py`, `vacuum_coverage/launch/coverage.launch.py` | `robot` / `robot_radius_m` pass-through (011-R06); the skeleton's `vacuum_wheel_bridge_node` gets the resolved profile instead of `sim_bridge.yaml`; `nav.launch.py` extends its existing rewrite function | ros-dev |
| `tools/sim_bench/build_p3_model.py` | 011-R08 (reuses the steps of `build_robot_model.py`) | sim-operator |
| `tools/sim_bench/robot_smoke.py` | 011-R09; uses `tools/sim.sh` and the `bridge_live_*` helpers for bring-up; ROS domain 231 (the sim-bridge live tools row of spec 000 §7) | sim-operator |

## Conversion notes for `p3dx.yaml`

- The P3 model frame is already x forward, so `base_link` = model origin with no rotation, `forward_yaw_offset` 0.
- `laser_xyz` = (0.0776, 0.0, 0.1611) and `camera_xyz` = (0.1293, 0.0141, 0.2638) in the model frame, used as base_link
  coordinates. The laser script is the same one, so `scan_*` stay at the myRobot values.
- `camera_quat` for an optical frame looking along +x with no pitch is (-0.5, 0.5, -0.5, 0.5) (x y z w); the real pitch
  is a placeholder until T1105.
- `footprint_to_base_z`: placeholder 0.14 (wheel radius 0.0975 + wheel z offset 0.0413 below the origin, computed from
  the report, not measured).
- `joint_sign`: placeholder +1.0 (stock P3 scripts drive forward with positive joint velocities; not measured).

## Risks

- The P3 may not fit through some House gaps with radius 0.34 m. The smoke test drives straight in open space only.
- Removing a script from the model once made the simulator segfault headless (`.sim/robot_report.txt`); the build and the
  smoke test run in GUI mode (`SIM_HEADLESS=0`), like every other simulator task.
