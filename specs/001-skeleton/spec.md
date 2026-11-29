# 001: Walking skeleton

Status: draft for review · Deadline: 2026-11-10 · Milestone: complete system running with stubs

## Goal

Bring up, with a single command, the IA368II orchestrator, `twist_mux`, the submode supervisor and a
stub for each module, all integrated through the spec 000 contract. The robot must move in CoppeliaSim
and the stuck → escape → back-to-coverage cycle must work with fake data. Every following spec swaps one
stub for a real implementation without touching the rest.

## Out of scope

- Real navigation, SLAM, YOLO, schedule, graphical interface, RL and cloud.
- Replacing the IA368II `myrobot_server` (D-08).

## Usage scenarios

1. **Happy path.** With the system up, the user calls `start`. The orchestrator goes to CLEANING, the supervisor
   publishes COVERING and the robot moves through the coverage stub.
2. **Stuck.** During coverage, the detector stub publishes a `StuckEvent`. The supervisor switches to
   ESCAPING and calls the escape action. The escape ends successfully and the supervisor returns to COVERING.
3. **Escape fails.** The escape times out. The supervisor publishes ESCAPE_FAILED, activates the stop lock and
   emits an error notification. The robot stays still.
4. **Teleoperation.** In any mode, a teleoperation command takes precedence over the automatic actuators.
   The stop lock still takes precedence over teleoperation.

## Requirements (EARS)

| ID | Requirement | Verification |
|---|---|---|
| 001-R01 | The system shall come up with a single `ros2 launch vacuum_bringup skeleton.launch.py`, containing the IA368II nodes, `twist_mux`, the supervisor and the stubs. | launch_testing |
| 001-R02 | When startup finishes, the IA368II lifecycle manager and `lifecycle_manager_core` shall answer `true` on `is_active`. | launch_testing |
| 001-R03 | The system shall have exactly one publisher on `/myRobot/cmd_vel`, and it shall be `twist_mux`. | contract |
| 001-R04 | Every interface in `topics.yaml` whose `since` is `"001"`, or that has no `since` (inherited, frozen), shall exist with the declared type and QoS. Interfaces with a later `since` (even if `frozen: true`, e.g. `/detections_markers`, `"009a"`) are out of scope for this spec and are required only from their own spec onward. | contract |
| 001-R05 | While the orchestrator mode is neither CLEANING nor AUTODOCKING, the supervisor shall publish the NONE submode. | unit |
| 001-R06 | When the mode changes to CLEANING, the supervisor shall publish COVERING within 0.5 s and send a goal to `/myRobot/cover_room`, except while `coverage_blocked` is true (the task of this CLEANING session ended and docking was requested, 005-R30; amendment A2, 2026-11-29). | launch_testing |
| 001-R07 | When it receives a `StuckEvent` with submode COVERING or with mode AUTODOCKING, the supervisor shall cancel the ongoing action, publish ESCAPING within 0.5 s and send a goal to `/myRobot/escape`. | launch_testing |
| 001-R08 | When the escape action ends successfully, the supervisor shall return to the submode it had before the stuck event. | launch_testing |
| 001-R09 | If the escape action fails or exceeds `escape_timeout_s` (default 20 s), the supervisor shall publish ESCAPE_FAILED, publish `true` on `/myRobot/mux/lock_stop` and emit a `Notification` of severity ERROR with code `ESCAPE_FAILED`. | launch_testing |
| 001-R10 | While `/myRobot/mux/lock_stop` is `true`, the velocity on `/myRobot/cmd_vel` shall be exactly zero, whatever the driving inputs, and `twist_mux` shall remain its only publisher. | launch_testing + `tools/probes/mux_lock_probe.sh` |
| 001-R11 | While there are messages on `/myRobot/mux/teleop` within the input timeout, `twist_mux` shall forward the teleoperation and ignore lower-priority inputs. | launch_testing |
| 001-R12 | The system shall remap the IA368II `cleaning_server` output to `/myRobot/legacy/cleaning_cmd_vel` and the `autodocking_server` output to `/myRobot/mux/docking`, without changing the code of those nodes. | contract |
| 001-R13 | Where CoppeliaSim is running, the wheel bridge shall convert `/myRobot/cmd_vel` into wheel velocities of the robot in the scene. | manual (short video) |
| 001-R14 | The repository shall contain a script that measures simulation steps per second of the *House* scene in synchronous, headless mode, and the result shall be recorded in decision D-11. | manual |
| 001-R15 | When there is a push, continuous integration shall run `colcon build` and `colcon test` on a matrix of Jazzy and Lyrical containers, without CoppeliaSim. | CI |
| 001-R16 | The `escape_server` stub shall accept the parameter `outcome` (`succeed`, `fail`, `hang`) so that scenarios 2 and 3 are testable without the simulator. | unit |
| 001-R17 | The system shall satisfy 001-R01 to 001-R12, 001-R16, 001-R18 to 001-R22 and the unit part of 001-R23 on both Jazzy and Lyrical, with the same code and the same configuration. | CI (matrix) |
| 001-R18 | The configuration shall explicitly declare `use_stamped: false` on `twist_mux`, and the contract test shall fail if `/myRobot/cmd_vel` has a type other than `geometry_msgs/msg/Twist`. | contract |
| 001-R19 | While `/myRobot/mux/lock_stop` is `true`, the `stop_guard` shall publish a zero `Twist` on `/myRobot/mux/stop` at 10 Hz or faster, and while it is `false` it shall publish nothing. The lock shall be latched: if `lock_stop` stops arriving, the guard keeps publishing zero. | unit + node |
| 001-R20 | The `twist_mux` configuration shall order the priorities `stop input > stop lock > every driving input` and give the `stop` input a timeout of at most 1 s. | contract (config) |
| 001-R21 | When the mode changes to AUTODOCKING while the submode is COVERING, the supervisor shall cancel the coverage and publish NONE. When the mode changes during ESCAPING, the escape shall continue and the submode after it shall be COVERING for CLEANING and NONE for AUTODOCKING. | unit |
| 001-R22 | The stop lock shall be independent of the submode: it shall stay `true` until the reset service `/myRobot/supervisor/reset` is called, even if the mode leaves CLEANING or the node is deactivated and activated again; while it is `true`, a CLEANING mode shall not start coverage. When the reset is called while the mode is CLEANING and no goal runs, the supervisor shall then request docking under the dock-when-idle rule of 005-R30 (with `dock_after_coverage` true, the default; amendment A2, 2026-11-29). | unit + node |
| 001-R23 | Where the CoppeliaSim bridges of `vacuum_sim_bridge` drive the robot model (D-27), the wheel bridge shall write the wheel speeds in m/s to the float signals `<h>leftVel` and `<h>rightVel` (`<h>` = integer handle of `robot_path`) at `write_rate_hz` while a command is younger than `cmd_timeout`, and the scan bridge shall read the ranges from the float-array property `scan_signal` (`signal.distSignal`, 452 values expected, any count accepted with a warning) of `robot_path`; names and units are those of `contracts/interfaces.md`, section *Simulator interface*. | unit (fake `SimClient`) + sim (local, `test_sim_live.py`) |

## Definition of done

- All automatic tests for 001-R01 to 001-R12, 001-R16, 001-R18 to 001-R22 and the unit part of 001-R23 passing in CI, on Jazzy and Lyrical.
- Video of up to 1 minute showing scenarios 1 to 4 in CoppeliaSim.
- D-11 recorded in `specs/000-system/spec.md` with the steps/s measurement.
