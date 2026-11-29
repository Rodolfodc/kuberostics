# 012: Dock (pluggable dock strategy, beacon, dock in the robot model)

Status: draft for review · 2026-11-29 · Depends on: 001 (skeleton, mux, supervisor), 003 (map and `map -> my_robot_odom`
TF, 003-R30), 005 (Nav2 chain, stuck and escape, 005-R30 dock request), 011 (robot profile; **not on `main`**, only on
`origin/docs/spec-009b-and-agents`) · Used by: 009b (CHARGED is the sync window), 006 (the dock job that sends `start`)

Numbering: spec 012 (009b, 009c and 011 exist only on `origin/docs/spec-009b-and-agents`). Decisions **D-37 to D-41**
(D-32 to D-36 are taken by proposals of 009b, 009c and 011 on that branch) and open questions **Q-27 to Q-36** (Q-25 and
Q-26 are the highest on that branch). Tasks are T12xx.

Position in the cut order (Art. IX.3): docking is **not** one of the six core modules and is not in the cut list, but it
is not on the critical path either. The behaviour that exists today (IA368II `autodocking_server` on `mux/docking`,
D-05) stays the default until `dock_navigator` passes the conformance tests (012-R20, Art. IV.2). Today (2026-11-29) is
five days before the 2026-12-04 deadline: the **minimum** worth delivering is the contract, the stub, the conformance
tests, the beacon and the scene dock; `dock_navigator` is the late item (see the plan, "Schedule and cut line").

## Goal

The robot returns to a charging base placed in the House scene, using a **dock strategy node that can be swapped for
another one** through a launch argument, without touching the supervisor, the mux or the IA368II orchestrator. The spec
fixes the contract of a dock strategy (what is requested, what is reported, which topics, which lifecycle, which
conformance tests), the default strategy `dock_navigator` (Nav2 to an approach pose, then a beacon-guided final
approach), the dock as part of the robot model (profile block, scene object), and the changes the supervisor needs.

## Out of scope

- Changing the IA368II mode machine or its battery simulation (Art. II, D-08): the supervisor keeps requesting AUTODOCKING
  (005-R30); `myrobot_server` keeps simulating the battery and charging.
- The decision of *when* to dock (005-R30 and the IA368II low-battery rule 0.25) and of *when to leave* the dock (an
  external `start`, spec 006 or a person). `BatteryPolicy` of the course work is not ported (policy, not a toolbox).
- Stuck detection and escape (spec 005 owns them; the dock reuses them through the supervisor, 001-R07).
- Cleaning-time room planning from the dock (spec 000 section 8, future work).
- Real-robot docking: the beacon is simulated by a script in the scene (D-41).
- Deploying a third-party strategy package to K3s: strategy nodes move the robot and always run on it (Art. VI, VII).

## Facts this spec relies on

Checked on 2026-11-29 unless marked **unverified**.

| Fact | Source |
|---|---|
| `behaviour_server` goes AUTODOCKING to CHARGING when `/myRobot/charging_base/strengthSignal` is above **0.8**, and it keeps the **last** value received (`_near_base` is only updated on a message). | `src/deps/IA368II/.../behaviour_server.py` lines 139-141, 169-170 |
| `myrobot_server` publishes both charging-base topics at 5 Hz with **random** values (in AUTODOCKING, CHARGING, CHARGED: strength 1.0 with 30 % chance per tick, else 0.5; otherwise 0.0 to 0.4) and simulates the battery (drains 0.002 per tick in CLEANING, charges 0.004 per tick in CHARGING). | `myrobot_server.py` lines 134-165 |
| The IA368II `autodocking_server` is a placeholder: while the mode is AUTODOCKING it publishes `angular.z = -0.5 * relativeAngle`, `linear.x = 0.1 + 0.2 * strength` on `/myRobot/cmd_vel` (remapped to `mux/docking`, D-05). | `autodocking_server.py` lines 111-118 |
| `stop` in CLEANING gives AUTODOCKING and sets a latch; `start` forces CLEANING from any mode; CHARGING ends in CHARGED when the latch is set, else in CLEANING, at battery >= 0.999. | `behaviour_server.py` lines 144-174; spec 005 Q-12 |
| Course beacon: `strength = 1 - dist / 2 m`, **published only while the docking sensor is inside the beam** (stale means lost); `relativeAngle` in rad, 0 ahead, **positive = dock on the left**, range +-pi; the beam is a +-7 degree wedge, about 5 cm wide at the dock and 50 cm at 2 m; charging starts when the docking sensor is within 10 cm of the beam origin. | `/home/rodolfo/Documents/IA368-II/temp/docs/autodocking.md`, `temp/CLAUDE.md` facts 2 and 7 (owner's course work, outside the repository) |
| Course robot: **rear bumper only** (force sensor at robot y = -0.13, forward is +y); the front sensor has a blind zone below 0.10 m. | `temp/CLAUDE.md` fact 1 |
| Course bridge quirk `cmd_scale = 0.1` (the course bridge divides by 0.0975 and the scene by 0.05 again, about 10.3 times too fast). Our `vacuum_sim_bridge` uses wheel radius 0.05 and takes m/s. **Whether it has a residual gain is unmeasured** (sim-operator, Q-28). | `temp/CLAUDE.md` fact 3; `topics.yaml` `parameters.sim_bridge` |
| The House scene has **no dock**; `scene_house.ttt` is read-only and `tools/sim.sh` already works on a copy (`.sim/scene-<port>.ttt`, source selectable with `SCENE_SRC`). The robot model keeps `dockingSensor`, `battery`, `bumper`, `forceSensor`. | `tools/sim.sh`; spec 000 Q-01 |
| `mux/docking` priority 40 is the lowest input; Nav2 drives on `mux/nav` (60); escape on `mux/escape` (80). | `docs/lifecycle-managers.md`; spec 000, Motion chain |
| `stuck_detector` counts a command as motion when `abs(v) >= 0.05 m/s` or `abs(w) >= 0.20 rad/s` (`cmd_linear_min_m_s`, `cmd_angular_min_rad_s`) over a 3 s window. The course creep speed is 0.07 m/s, above 0.05. | `topics.yaml` `parameters.stuck_detector` |
| The course autodocking is a single 1686-line generated file; the modules it is generated from (`docking/*.py`) are **not present** in the checkout; the class list and code are in `temp/autodocking.py`. | `temp/autodocking.py` |

**Unverified, needs the sim-operator** (branch `chore/dock-scene-inspection`, in progress; see "Dependencies on
measurements"): the exact beacon protocol of the course scene (which signal names, whether the robot's `dockingSensor`
script emits a `Beacon` signal the base answers, update rate); the pose of `dockingSensor` in the robot model; whether
the model `battery` script hard-stops the wheels at 0; the wheel gain; the dock pose and size in the House copy; the
real-time factor to scale timeouts.

## Decisions of this spec

| ID | Status | Decision | Rationale |
|---|---|---|---|
| D-37 | Proposed (owner decision a, 2026-11-29; design proposed here) | The dock is part of the **robot model**: the profile of spec 011 gets a `dock` block (pose in the map frame, beam geometry, approach pose, arrival radius, contact distance, scene object). One pure helper reads it; the scene setup script, the beacon bridge and `dock_server` all consume the same numbers. It needs an **amendment of 011-R02 and D-36** ("no other key" becomes "and the `dock.*` keys"). The block reaches only `dock_server` and the setup tools, like `robot_radius_m`. | A second robot model (P3-DX) has another dock pose and beam; one source of truth avoids drift between the scene, the bridge and the node. Depends on spec 011, which is not on `main`: if 011 is dropped, the block lives in `vacuum_dock/config/dock.yaml` with the same keys (no other change). |
| D-38 | Proposed | A **dock strategy is a node with a fixed contract**: node name `dock_server`, a `LifecycleNode` under `lifecycle_manager_core`, one action `/myRobot/dock` (`vacuum_interfaces/action/Dock`), motion only on `/myRobot/mux/docking` (plus `NavigateToPose` goals for strategies that use Nav2), telemetry on `/myRobot/telemetry/dock_server`. The implementation is chosen at launch with `dock_strategy:=<name>, with <name> one of ia368ii, stub, navigator, or <package>:<executable>`; default `ia368ii` (today's behaviour, no `dock_server`) until `navigator` passes the conformance tests (012-R20 to R23, Art. III.5, Art. IV.2). | Pluggable by construction (owner decision c): the supervisor and the mux see one interface; a new strategy is a new executable plus the conformance run. Same-name pattern as `coverage_server` and `escape_server`. |
| D-39 | Proposed | **Who declares arrival.** The orchestrator declares it for the *mode*: IA368II goes AUTODOCKING to CHARGING when strength > 0.8, i.e. about **0.4 m** from the dock, long before contact; our supervisor never ends AUTODOCKING and never cancels docking for that flip. The `dock_server` declares it for the *robot*: `success = true` only on its own contact criterion (012-R12), and it keeps driving through the CHARGING flip (012-R08). The supervisor keeps the `DOCKING` submode until the Dock result. This **amends D-05, 001-R21 and the 001 plan row "mode not in {CLEANING, AUTODOCKING}: cancels ongoing actions"** (amendment A3, below). | `behaviour_server.py:141` flips the mode early. With D-05 alone the robot would stop 0.4 m short and the dock would never be reached; with the mode as the only arrival signal a strategy could never report a failed approach. The orchestrator also moves on fast: `myrobot_server` charges 0.004 per 0.2 s tick (0.02 per wall second), and with the stop latch set (dock when idle, 005-R30) `behaviour_server` goes CHARGING to CHARGED at 0.999, about 10 s of wall time after the flip when docking from 0.8; the last 0.3 m at 0.07 m/s or less takes about 4 s of simulated time, 20 s or more of wall time at 0.19x. The goal therefore has to survive CHARGED too (012-R07). |
| D-40 | Proposed | `dock_navigator` has two phases: (1) Nav2 `NavigateToPose` to the approach pose in front of the beam, on our map; (2) a beacon-guided final approach, started only after the Nav2 goal has ended (012-R07). Phase 2 reuses a **small set of pure toolbox classes** adapted from the course work (geometry helpers, `ApproachBehaviour` narrowed to (angle, strength), `rotate_toward`, `TimedManeuver`, a strength-progress watchdog); everything else of the 1686-line file is not ported (plan, "Reuse of the course autodocking code"). | The owner doubts the course modules fit a strategy node: most of them do not (random-walk search, breadcrumb return, battery policy, stuck and trap memory all duplicate what Nav2, spec 005 and the orchestrator already do). D-18 to D-20 apply: classes only compute. |
| D-41 | Proposed (owner decision b; remaps are Art. II adaptation 2) | The beacon is **real in the simulator**: a script on a dock object in the scene answers with the course formula, and the new `vacuum_sim_bridge` node `my_robot_charging_base_node` publishes `/myRobot/charging_base/strengthSignal` and `relativeAngle` **continuously** (10 Hz) with **0.0 meaning "no beam"**. The launch remaps the two charging-base outputs of `myrobot_server` to sinks (`/myRobot/legacy/strengthSignal`, `/myRobot/legacy/relativeAngle`) when `beacon:=sim`, and the `autodocking_server` output to `/myRobot/legacy/docking_cmd_vel` when `dock_strategy` is not `ia368ii` (as D-04 does for `cleaning_server`). The battery stays simulated by IA368II (D-08). `my_robot_charging_base_node` is one more plain node under the **D-26 exception that D-27 proposes and the owner has not yet decided** (a ZeroMQ client like the other four bridges); it is listed in `docs/lifecycle-managers.md` with them, and the owner's answer on D-27 covers it. `beacon:=ia368ii` (default until the dock passes) keeps the random fake. | Two publishers on the frozen charging-base topics would mix the fake (30 % chance of strength 1.0 every tick, which flips the mode within about a second, wherever the robot is) with the real beam. Publishing only inside the beam, as the course does, would leave `behaviour_server._near_base` at its last value (True after a dock) and the next AUTODOCKING would flip to CHARGING at once: hence a continuous publication with 0.0 outside. |

Constitution: **no amendment is needed.** Art. II adaptations 1 and 2 (submode, launch remap) are used; Art. III.2, III.3
and III.5 hold; Art. VI.1 holds (only `twist_mux` publishes on `/myRobot/cmd_vel`).

## The dock strategy contract

Everything below is what any strategy implements. The conformance tests (section at the end) are generated from it.

| Item | Contract |
|---|---|
| Node name | `dock_server` (fixed; stubs and real strategies share it) |
| Kind | `LifecycleNode`, in `lifecycle_manager_core` after `escape_server`, before `supervisor` |
| Action | `/myRobot/dock`, `vacuum_interfaces/action/Dock` (below) |
| Motion output | `geometry_msgs/Twist` (unstamped, D-13) on `/myRobot/mux/docking` only; `max_publishers` 1 on that topic (the `autodocking_server` is remapped to a sink) |
| Nav2 | optional: `NavigateToPose` goals on `/navigate_to_pose`; the strategy cancels its own goal (012-R06) |
| Inputs | `/myRobot/charging_base/strengthSignal` and `relativeAngle` (`std_msgs/Float32`), `/myRobot/behaviour/mode`, TF `map -> base_link`; names are parameters (D-07) |
| Telemetry | `/myRobot/telemetry/dock_server` (`diagnostic_msgs/DiagnosticArray`, 1 Hz, D-20) |
| Selection | launch argument `dock_strategy` (012-R20) |

```
# vacuum_interfaces/action/Dock.action (proposed; Contract needs)
# Goal
uint8 DOCK=0
uint8 UNDOCK=1
uint8 command          # DOCK: reach the dock and stop in contact; UNDOCK: back out to the approach pose
float32 timeout_s      # 0 = the node parameter max_duration_s
---
# Result
bool success
string reason          # OK, ALREADY_DOCKED, NO_BEAM, NAV_FAILED, NAV_UNAVAILABLE, BLOCKED, TIMEOUT, MODE_LEFT, CANCELED, DEACTIVATED
string strategy        # "navigator", "stub", ... like Escape.strategy
float32 duration_s
float32 final_strength # last valid beam strength, 0.0 if none
---
# Feedback (at least 1 Hz while a goal is active)
string phase           # APPROACH_NAV, ALIGN, BEACON, REACQUIRE, SETTLE, DOCKED, UNDOCK
float32 elapsed_s
float32 strength       # 0.0 = no beam
float32 distance_to_approach_m   # -1.0 when not applicable
```

Phase names are a closed set so that tests and the supervisor can read them; a strategy that has no use for one never
reports it.

## Robot profile `dock` block (D-37)

Added to `vacuum_sim_bridge/config/robots/<name>.yaml` (spec 011), same `/**` `ros__parameters` block, **dotted keys**.
Numbers marked **placeholder** wait for the sim-operator measurements.

| Key | Type | Default (myrobot) | Meaning | Consumers |
|---|---|---|---|---|
| `dock.frame_id` | string | `world` (sim) | the numbers above are **sim world** coordinates; `map -> my_robot_odom` is an identity static transform today (003-R30), so the `map` values equal them only if the recorded start pose is the origin; the launch converts when it hands the block over (**Q-29**) | all |
| `dock.x`, `dock.y` | double | 4.100, 5.386 | position of the **beam origin** (m); **measured and confirmed by the owner (2026-11-29, sim-operator, PR #84, `tools/sim_bench/DOCK_SCENE_FACTS.md`)**: `/chargingBase` at world (4.100, 5.386, 0.050), in the bare wall pocket at the east end of the kitchen north wall | all |
| `dock.yaw` | double | -pi/2 | direction the beam points, out of the dock toward the room: world -y (the object yaw is -180 deg, the beam axis is world -y); the robot docked front-first at (4.100, 5.216) faces +pi/2 = `yaw + pi` | all |
| `dock.beam_half_angle_deg` | double | 7.0 | half angle of the wedge (course) | scene script |
| `dock.beam_range_m` | double | 2.0 | beam length; `strength = 1 - d / beam_range_m` | scene script, helper |
| `dock.contact_distance_m` | double | 0.10 | docking sensor to beam origin distance that counts as docked; the course Charging flag is at d <= 0.10 m, checked once per second; docked, the sensor is **0.080 m** from the beam origin (strength 0.96). `contact_strength = 1 - 0.10 / 2 = 0.95`; the margin to the docked value is 0.01 (strength noise: Q-31). Replaces the course 0.93 / 0.14 m | `dock_server` |
| `dock.approach_distance_m` | double | 1.2 | approach pose: this far from the beam origin along the beam axis, facing the dock (beam width there: about 0.30 m) | `dock_server` |
| `dock.arrival_radius_m` | double | 0.15 | the Nav2 phase counts as arrived within this of the approach pose | `dock_server` |
| `dock.undock_distance_m` | double | 0.6 | reverse distance of an UNDOCK goal (enough to leave the dock inflation zone, **placeholder**, Q-34) | `dock_server` |
| `dock.body_size` | double_array | from the scene | the dock model `/chargingBase` already exists in the scene (PR #84); it and the cabinets are **not respondable**, so `/scan` and the costmap may not see them (Q-37); size is read from the model, not created | scene setup script |
| `dock.scene_path` | string | `/chargingBase` | alias of the dock object in the scene copy | setup script, beacon script |
| `dock.sensor_path` | string | `/myRobot/dockingSensor` | object whose pose measures the beam geometry; **our `models/myRobot.ttm` has no beacon or sensor script**, so the beam logic lives entirely in the dock script (012-R32); the Kinect sits 1 cm in front of the docking sensor inside the beam (Q-38) | beacon script |
| `dock.strength_signal`, `dock.angle_signal` | string | `StrengthSignal`, `RelativeAngle` | suffixes of the float signals `<h><suffix>` written by the dock script (`<h>` = handle of `robot_path`, as 001-R23); **names to confirm against the course scene** | script, bridge |
| `dock.rate_hz` | double | 10.0 | publication rate of the beacon bridge | bridge |

The pure helper `robot_profile.dock_block()` (spec 011 `robot_profile.py`) returns a `DockProfile` with
`approach_pose()` (x, y, yaw of the approach pose) and `contact_strength()`; both have unit tests. The launch hands the
block to `dock_server` as parameters (`dock.*`), explicitly, as for `robot_radius_m` (D-36).

## Requirements (EARS)

### Strategy contract

| ID | Requirement | Verification |
|---|---|---|
| 012-R01 | The dock strategy shall run as the node `dock_server`, a `LifecycleNode`, listed in `lifecycle_manager_core` after `escape_server` and before `supervisor`, whichever implementation is selected. | conformance C01, launch test |
| 012-R02 | While active, `dock_server` shall serve the action `/myRobot/dock` (`Dock`). While not active it shall reject goals. While a goal runs it shall reject a second one. | conformance C02, C03 |
| 012-R03 | `dock_server` shall publish `Twist` only on `/myRobot/mux/docking` and shall never publish on `/myRobot/cmd_vel` or on another mux input; a strategy that uses Nav2 shall move the robot in its Nav2 phase only through `NavigateToPose` goals (Art. III.3, Art. VI.1). | conformance C04 |
| 012-R04 | When no goal is active, and from `silence_s` (0.5 s, the mux input timeout) after a goal ends, is cancelled or the node is deactivated, `dock_server` shall publish no `Twist`; its last message shall be a zero `Twist` or it shall stop publishing. | conformance C05, C06 |
| 012-R05 | When a goal is cancelled, the node deactivated or shut down, a strategy with a Nav2 phase shall cancel its own `NavigateToPose` goal within `nav_cancel_s` (1.0 s) (same rule as 005-R31). | conformance C07 |
| 012-R06 | A strategy shall not have its Nav2 goal and its `mux/docking` commands active at the same time: the beacon phase starts after the Nav2 goal has finished or its cancellation is confirmed (`mux/nav` has priority 60 and would override `mux/docking`, 40). | conformance C08 |
| 012-R07 | While the orchestrator mode is AUTODOCKING, CHARGING or CHARGED, `dock_server` shall keep a DOCK goal running through the AUTODOCKING-to-CHARGING flip and through CHARGING-to-CHARGED (D-39). When the mode is anything else (CLEANING, IDLE, unknown) while a DOCK goal runs, it shall stop commanding within 0.5 s and end the goal with `success = false`, `reason = MODE_LEFT`. An UNDOCK goal (012-R58) is the reverse: it aborts with `MODE_LEFT` when the mode is not CLEANING. | conformance C09, C10, C10b |
| 012-R08 | Every goal shall end within `timeout_s` (0 = parameter `max_duration_s`, default 180 s, multiplied by `sim_slowdown`) with `reason = TIMEOUT` at the latest; every phase shall have its own bound (Art. VI.3). | conformance C11 |
| 012-R09 | While a goal is active the node shall publish feedback at 1 Hz or faster with `phase` from the closed set. | conformance C12 |
| 012-R10 | The result shall carry `strategy` (non-empty), `duration_s` and `final_strength`. | conformance C13 |
| 012-R11 | If, when a DOCK goal arrives, the contact criterion of 012-R12 already holds for `contact_hold_s`, the node shall end the goal at once with `success = true`, `reason = ALREADY_DOCKED`, no motion. | conformance C14 |
| 012-R12 | A DOCK goal shall end with `success = true` only when the node's own contact criterion holds: valid beam strength at least `contact_strength` for `contact_hold_s` (default 0.5 s), or another criterion documented by the strategy that does not use the orchestrator mode. On success the node shall stop publishing at once (the creep speed is above the stuck detector threshold, so silence is required, Q-31). | conformance C15 |
| 012-R13 | The node shall treat `strengthSignal <= 0.0`, or a value older than `signal_timeout_s` (0.6 s), as **no beam**, and shall not steer on it. | conformance C16 |
| 012-R14 | The node shall limit its commands: `abs(v) <= max_linear_m_s` (default 0.20) and `abs(w) <= max_angular_rad_s` (default 1.0); between `slow_strength` (0.70) and `contact_strength` the linear speed shall not exceed the linear taper from `max_linear_m_s` at `slow_strength` down to `v_creep` (0.07) at `contact_strength` (the course `ApproachBehaviour` law), and `v <= v_creep` at or above `contact_strength`. | conformance C17 |
| 012-R15 | The node shall publish telemetry at `telemetry_rate_hz` (1 Hz) on `/myRobot/telemetry/dock_server` with at least the keys `phase`, `goals_total`, `goals_succeeded`, `goals_failed`, `last_reason`, `strength`, `strategy`, and shall log every phase transition and every result at INFO (D-20). | conformance C18 |
| 012-R16 | Configure, activate, deactivate and cleanup shall be repeatable (three cycles) and cleanup shall release timers, subscriptions, publishers, the action server and the Nav2 client. | conformance C01 |
| 012-R17 | The strategy shall not own policy: it does not request AUTODOCKING, does not read the battery to decide to dock, and does not publish the mode or the stop lock (D-19; Art. II). | inspection + conformance C19 |

### Selection and launch

| ID | Requirement | Verification |
|---|---|---|
| 012-R20 | `skeleton.launch.py` and `vacuum_dock/launch/dock.launch.py` shall accept `dock_strategy:=<name>, with <name> one of ia368ii, stub, navigator, or <package>:<executable>` (default `ia368ii`). Names resolve through `vacuum_dock/config/strategies.yaml`; a `<package>:<executable>` pair starts that executable under the node name `dock_server`; an unknown name fails at startup with the list of names. Switching the default to `navigator` is a separate task that requires the conformance tests on both distros and the simulator run (T1220). | launch_testing |
| 012-R21 | With `dock_strategy:=ia368ii` the launch shall start no `dock_server` and shall keep D-05 (`autodocking_server` on `mux/docking`); the supervisor `dock_goal_enabled` shall be false. With any other value it shall remap the `autodocking_server` output to `/myRobot/legacy/docking_cmd_vel` (sink, nobody subscribes), start `dock_server`, and set `dock_goal_enabled` true. Exactly one node publishes on `mux/docking` in each case. | contract (live graph, `max_publishers`) |
| 012-R22 | With `beacon:=sim` the launch shall start `my_robot_charging_base_node` and remap `myrobot_server`'s `strengthSignal` and `relativeAngle` outputs to `/myRobot/legacy/strengthSignal` and `/myRobot/legacy/relativeAngle`; with `beacon:=ia368ii` (default) it shall start neither and leave the topics to `myrobot_server`. The remaps shall be **node-scoped** (on the `myrobot` node only, the way `IA368II_REMAPS` does it per executable in `skeleton.launch.py`): `behaviour_server` and `autodocking_server` subscribe to the same names and must keep reading the real topics. Exactly one node publishes each charging-base topic. `dock_strategy:=navigator` shall refuse `beacon:=ia368ii` at startup (a random signal cannot be steered on). | launch_testing + contract |
| 012-R23 | `dock_server` shall appear in `lifecycle_core.yaml`, `node_classification.yaml` and `docs/lifecycle-managers.md`; `sim_slowdown` shall scale `max_duration_s`, `nav_cancel_s` and the phase bounds of the strategy, and not `silence_s` or `signal_timeout_s` (same rule as the mux timeouts). | config test |
| 012-R24 | `vacuum_dock` shall bring up alone (Art. III.1): `dock.launch.py` starts the selected strategy with a fake beacon and mux, without the simulator. | launch_testing |

### Beacon (simulated, D-41)

| ID | Requirement | Verification |
|---|---|---|
| 012-R30 | The node `my_robot_charging_base_node` shall read the float signals `<h>StrengthSignal` and `<h>RelativeAngle` (profile `dock.*_signal`) and publish `std_msgs/Float32` on `/myRobot/charging_base/strengthSignal` and `relativeAngle` at `dock.rate_hz`, **continuously**. Outside the beam, or when the signal is missing, it shall publish `strengthSignal = 0.0` and `relativeAngle = 0.0`. | unit (fake `SimClient`) |
| 012-R31 | Inside the beam the strength is `clamp(1 - d / dock.beam_range_m, 0, 1)`, with `d` the distance from `dock.sensor_path` to the beam origin; `relativeAngle` is the bearing of the beam origin in the sensor frame, `+x` forward, **positive = dock on the left**, in (-pi, pi]. | sim (local, script) + unit (geometry of the helper) |
| 012-R32 | The dock script on the scene copy shall treat as inside the beam only points ahead of the beam origin, within `dock.beam_half_angle_deg` of its axis and within `dock.beam_range_m`. | sim (local) |
| 012-R33 | The relative-angle sign convention shall be tested at the bridge (a dock to the left gives a positive angle) and stated in `interfaces.md`; the IA368II placeholder steers with `-0.5 * angle`, the opposite sign to the course convention (Q-32). | unit + inspection |

### Scene dock (D-37, D-41)

| ID | Requirement | Verification |
|---|---|---|
| 012-R40 | `tools/sim_bench/dock_scene_setup.py` shall create the dock in the **running working copy** of the scene (`.sim/scene-<port>.ttt`, never `scene_house.ttt`): a static respondable body of `dock.body_size` at `dock.x`, `dock.y`, `dock.yaw` named `dock.scene_path`, a dummy at the beam origin, and a child simulation script implementing 012-R31 and 012-R32, reading every number from the profile `dock` block. It shall be idempotent (an existing dock object is replaced) and shall save the result as `.sim/house_dock.ttt`, so that `SCENE_SRC=.sim/house_dock.ttt tools/sim.sh start` loads it. | sim (local), report |
| 012-R41 | A pure helper `check_dock_site(grid, dock, robot_radius_m)` shall verify, on a saved occupancy map, that the approach pose and the corridor from the approach pose to the beam origin (width `2 * robot_radius_m`) are free, and that the dock body is on an occupied or border cell; `dock_scene_setup.py` shall run it on the map when one is given and fail otherwise. | unit (synthetic grid) |
| 012-R42 | The setup shall print, and write next to the scene copy, the YAML `dock` block it used, and the world-to-map conversion applied (Q-29), so that the profile and the scene cannot disagree. | sim (local) |

### Supervisor (amendment A3 to 001 and 005; ros-dev, `vacuum_supervisor`)

| ID | Requirement | Verification |
|---|---|---|
| 012-R50 | Where `dock_goal_enabled` is true, **while** the mode is AUTODOCKING, the submode is NONE, the stop lock is off, no goal runs and the attempts of this episode are not exhausted (R53), the supervisor shall publish the `DOCKING` submode within 0.5 s and send a DOCK goal on `/myRobot/dock` (a COVERING goal is cancelled first, 001-R21). The rule is level-triggered, so it also covers: an escape that began in CLEANING and ends after the mode became AUTODOCKING (the resume submode is then `DOCKING`, not NONE), a lock reset while AUTODOCKING, and a supervisor activated while the mode is already AUTODOCKING. | unit + node |
| 012-R51 | The supervisor shall **not** cancel the dock goal when the mode changes from AUTODOCKING to CHARGING or from CHARGING to CHARGED (D-39); the 001 rule "mode not in {CLEANING, AUTODOCKING}: cancels ongoing actions" shall read "mode not in {CLEANING, AUTODOCKING, CHARGING, CHARGED} while DOCKING". | unit |
| 012-R52 | When the mode is CLEANING, IDLE or unknown while DOCKING (for instance a user `start` gives CLEANING), the supervisor shall cancel the dock goal and publish NONE. | unit |
| 012-R53 | When the Dock result has `success = true` the supervisor shall publish NONE and an INFO `Notification` `DOCKED`. When it has `success = false` the supervisor shall retry the goal up to `dock_max_attempts` times (default 3, one attempt per goal, `dock_retry_delay_s` 3 s apart), then publish an ERROR `Notification` `DOCK_FAILED` and NONE, and send no further goal in this AUTODOCKING episode (Art. VI.3); the robot stays where it is and the orchestrator mode is not touched. | unit |
| 012-R54 | When a `StuckEvent` arrives while DOCKING, the supervisor shall cancel the dock goal, send `escape` (001-R07), and when the escape succeeds and the mode is AUTODOCKING or CHARGING, publish `DOCKING` and send a new DOCK goal (mode AUTODOCKING, CHARGING or CHARGED), counted as an attempt of 012-R53 (amends 001-R21: the resume submode for AUTODOCKING is now `DOCKING`, not NONE, where `dock_goal_enabled` is true). | unit |
| 012-R55 | While DOCKING, the supervisor shall cancel the goal and count a failed attempt when the Dock feedback is older than `dock_feedback_stale_s` (2.5 s), as 005-R34 does for `cover_room`. | unit |
| 012-R56 | The supervisor shall not end AUTODOCKING, shall not publish the mode and shall not decide arrival: the mode leaves AUTODOCKING only by IA368II rules (D-39). The request for docking itself stays as in 005-R30 (one `stop` request per idle episode; whether it is resent is Q-27). | inspection + unit |
| 012-R57 | Where `dock_goal_enabled` is false, every supervisor row shall behave as before this spec (001, 005 as merged). | unit (regression) |
| 012-R58 | Where `undock_on_start` is true (default **false** until the simulator shows Nav2 cannot plan from the dock, Q-34), when the mode changes from CHARGING, CHARGED or AUTODOCKING to CLEANING and the last Dock result was a success with no motion since, the supervisor shall send an UNDOCK goal and start `cover_room` only after its result (success or failure: a failure is notified and coverage is attempted anyway). | unit |

### Distros and tests

| ID | Requirement | Verification |
|---|---|---|
| 012-R60 | Every ROS part of this spec (`vacuum_dock`, the action, the bridge node, the launch, the supervisor rows, the conformance tests) shall build and pass on Jazzy and Lyrical with the same code (Art. X). `geometry_msgs/Pose2D` shall not be used (D-17); there is no distro-specific code. | CI matrix |
| 012-R61 | Tests that need CoppeliaSim (R31, R32, R40, the live docking run) run locally, are marked as such (Art. V.3) and write their result to `deploy/measurements/dock-live.md`; CI runs none. | marker |

## Conformance tests for any dock strategy

A pytest/`launch_testing` suite in `vacuum_contract_tests` (`test_dock_conformance.py`), parametrized by strategy
(`stub`, `navigator`, and any `<package>:<executable>` given by `DOCK_STRATEGY_UNDER_TEST`). The world is a **fake
harness**, not the simulator: a pure 2D kinematic robot driven by the `Twist` on `mux/docking`, a beam model producing
`strengthSignal` and `relativeAngle` with the course formula, a TF `map -> base_link`, a mode publisher, and a fake
`NavigateToPose` server that moves the robot along a straight line and can be told to fail or hang. A new strategy
passes when every test below passes on both distros; the stub passes them first (Art. IV.2).

| ID | Test | Requirement |
|---|---|---|
| C01 | Node name `dock_server`, lifecycle type; three configure/activate/deactivate/cleanup cycles, no leaked publishers or subscriptions afterwards | 012-R01, R16 |
| C02 | `/myRobot/dock` exists with the `Dock` type while active; a goal sent while inactive is rejected | 012-R02 |
| C03 | A second goal while one runs is rejected | 012-R02 |
| C04 | Over a full docking run the only `Twist` topic with a `dock_server` publisher is `mux/docking`; no publisher on `/myRobot/cmd_vel` or on the other mux inputs; messages unstamped | 012-R03 |
| C05 | No `Twist` when idle (no goal, 3 s window) | 012-R04 |
| C06 | After success, after cancel and after deactivate, no `Twist` from 0.5 s on | 012-R04 |
| C07 | Cancel, deactivate and shutdown during the Nav2 phase cancel the fake Nav2 goal within 1.0 s (skipped for a strategy that declares no Nav2 phase) | 012-R05 |
| C08 | The Nav2 goal and `mux/docking` commands are never active at the same time (fake Nav2 server hangs, then completes) | 012-R06 |
| C09 | Survives the AUTODOCKING-to-CHARGING flip at 0.4 m and the CHARGING-to-CHARGED flip (forced mid-run): the run continues and ends in contact | 012-R07 |
| C10 | DOCK goal, mode CLEANING (or IDLE, or an unknown string) mid-run: silence within 0.5 s and `reason = MODE_LEFT` | 012-R07 |
| C10b | UNDOCK goal: runs in mode CLEANING; mode CHARGED or AUTODOCKING mid-run aborts with `MODE_LEFT` (skipped for a strategy that declares no UNDOCK) | 012-R07, R58 |
| C11 | No beam for the whole run: ends with `success = false` within `timeout_s` and `reason` in {NO_BEAM, TIMEOUT}; a goal `timeout_s = 5` ends by 5 s plus 1 s | 012-R08 |
| C12 | Feedback at 1 Hz or faster, `phase` inside the closed set | 012-R09 |
| C13 | Result fields filled: non-empty `strategy`, `duration_s > 0`, `final_strength` in [0, 1] | 012-R10 |
| C14 | Started in contact: `ALREADY_DOCKED`, no motion | 012-R11 |
| C15 | From the approach pose, with the beam: `success = true`, robot within `contact_distance_m`, silent after success; success is **not** declared by the mode flip alone (mode forced to CHARGING at once, robot far: no success) | 012-R12 |
| C16 | `strength = 0.0` and a stale signal (publisher stopped 1 s) give no steering toward the last angle | 012-R13 |
| C17 | Speed limits over the whole run, including the taper between strength 0.70 and `contact_strength` and `v <= v_creep` above it | 012-R14 |
| C18 | Telemetry topic at 1 Hz with the required keys; transitions logged | 012-R15 |
| C19 | The node publishes no mode, no stop lock, no `start_stop` call, and reads no battery topic (checked on the graph: no such publisher or client, no battery subscription) | 012-R17 |
| C20 | Parameters: every `parameters.dock_server` key of `topics.yaml` is declared with its default | Art. I |
| C21 | Launch: unknown `dock_strategy` fails with the list of names; `ia368ii` starts no `dock_server` and `mux/docking` has one publisher (`autodocking_server`); other values start it and `mux/docking` has one publisher (`dock_server`); the `autodocking_server` sink has no subscriber | 012-R20, R21 |
| C22 | Launch: `beacon:=sim` leaves one publisher per charging-base topic; `navigator` with `beacon:=ia368ii` fails at startup | 012-R22 |

## Contract needs

Nothing below is applied by this change (`topics.yaml` and `interfaces.md` are not edited; one contract change in flight
at a time). The architect applies it in a separate change once the owner approves the spec and no other contract change
is in flight (T1201). Everything is `since: "012"`.

**`topics.yaml`**

- `actions`: `/myRobot/dock`, `vacuum_interfaces/action/Dock`, owner `dock_server`.
- `topics`: `/myRobot/telemetry/dock_server` (`diagnostic_msgs/msg/DiagnosticArray`, owner `dock_server`);
  `/myRobot/legacy/docking_cmd_vel` (`Twist`, owner `autodocking_server`, `sink: true`, only when the strategy is not
  `ia368ii`); `/myRobot/legacy/strengthSignal` and `/myRobot/legacy/relativeAngle` (`Float32`, owner `myrobot`,
  `sink: true`, only with `beacon:=sim`).
- `/myRobot/mux/docking`: owner becomes `dock_server` when `dock_strategy` is not `ia368ii` (today `autodocking_server`,
  D-05); `max_publishers: 1` stays.
- `/myRobot/charging_base/strengthSignal` and `relativeAngle` (**frozen**): the owner becomes `my_robot_charging_base_node`
  with `beacon:=sim`; type, QoS and meaning are unchanged; the new rule "published continuously, 0.0 = no beam"
  (D-41) is added as a note; `max_publishers: 1`.
- `lifecycle.lifecycle_manager_core`: add `dock_server` after `escape_server`.
- `parameters.dock_server`: `max_duration_s` (180.0), `timeout_s` handling, `signal_timeout_s` (0.6), `silence_s` (0.5),
  `nav_cancel_s` (1.0), `contact_hold_s` (0.5), `slow_strength` (0.70), `v_creep` (0.07, general: the speed at and above `contact_strength`), `max_linear_m_s` (0.20),
  `max_angular_rad_s` (1.0), `telemetry_rate_hz` (1.0), `nav_action` (`/navigate_to_pose`), `strength_topic`,
  `angle_topic`, `mode_topic`, `map_frame` (`map`), `base_frame` (`base_link`), and the `dock.*` keys handed by the launch.
  Navigator-only keys (`k_angle` 1.6, `w_max` 1.0, `align_rad` 0.55, `v_approach` 0.20, `v_creep` 0.07, `reacquire_spin_s`
  4.0, `reacquire_backup_s` 1.5, `reacquire_spin2_s` 6.0, `approach_stall_s` 8.0, `approach_progress` 0.015,
  `lateral_offsets_m`): defaults copied from the course work, **to be re-measured on `vacuum_sim_bridge`**.
- `parameters.dock_profile` (new group, validated by 011-R02 as amended): the `dock.*` keys of the table above.
- `parameters.supervisor`: `dock_goal_enabled` (false by default; the launch sets it true with `dock_strategy` other
  than `ia368ii`), `dock_max_attempts` (3), `dock_retry_delay_s` (3.0), `dock_feedback_stale_s` (2.5), `dock_action`
  (`/myRobot/dock`), `undock_on_start` (false).
- `parameters.skeleton_launch` and `parameters.dock_launch`: `dock_strategy` (`ia368ii`), `beacon` (`ia368ii`).
- `parameters.sim_bridge`: node `my_robot_charging_base_node` with `rate_hz` (10.0) and the `dock.*` signal keys.
- `parameters.sim_bridges_launch`: starts `my_robot_charging_base_node` only with `beacon:=sim`.

**`interfaces.md`**

- `action/Dock.action` (above), and the `Submode` constant `string DOCKING=DOCKING`.
- Notification registry: `DOCKED` (INFO, `supervisor`), `DOCK_FAILED` (ERROR, `supervisor`).
- Simulator interface: rows for the float signals `<h>StrengthSignal` and `<h>RelativeAngle` (dock script to bridge;
  names to confirm, Q-30), and the semantics of the two charging-base topics (strength formula, sign convention,
  0.0 = no beam).

**Other specs** (architect follow-ups after approval, not in this change): record D-37 to D-41 in spec 000 and add
`012-dock` to its spec map; amendment A3 to 001 (R21, the cancel row, the plan rows) and to 005 (R30 text on docking
and the `DOCKING` submode); amendment of 011-R02 and D-36 (`dock.*` keys); `docs/lifecycle-managers.md` and
`node_classification.yaml` (R23); the domain table of spec 000 section 7 (below); `docs/architecture.md` (new section for
`docs/diagrams/f6-dock-flow.mmd`).

**ROS domain IDs.** The space 1-232 is fully allocated (spec 000 section 7). The conformance suite lives in
`vacuum_contract_tests` and uses its range 190-219; `vacuum_dock` node and launch tests share the same range and run in
the same `colcon test` invocation as their owner (serialized), until the architect assigns a range.

## Dependencies on measurements (sim-operator, branch `chore/dock-scene-inspection`, in progress)

| Needed | Used by | Until then |
|---|---|---|
| Beacon protocol of the course scene: signal names, who emits `Beacon`, update rate, whether the base answers only when the robot sensor asks (Q-30) | R30 to R32, R40 | profile names marked "to confirm"; scene script written from the course description above |
| The dock base model of `Evaluation scene3.2_students.ttt` extracted to `.sim/` (local only, not committed) | R40 | the dock is a plain box plus the script |
| ~~Pose of `/myRobot/dockingSensor` in the model~~ **answered**: 0.080 m from the beam origin when docked; our model has no beacon or sensor script, battery decay 0 (so the `battery` script does not stop the wheels in a run), the Kinect is 1 cm ahead of the sensor in the beam (Q-38) | R31, `contact_distance_m` | profile updated |
| Whether the model `battery` script hard-stops the wheels (signal `<h>Battery` equal to 0, spec 000 Q-01 note 5) | live run | the live run sets the signal explicitly and records it |
| ~~Wheel gain of `vacuum_sim_bridge`~~ **measured: 0.94 linear, 0.92 angular** (not 1.0; the course `cmd_scale` quirk is not present). Residual compensation belongs in the bridge profile, never in `dock_server`; whether to compensate or to rely on closed-loop control is Q-28 | speeds, `v_creep`, stuck threshold | speeds stay physical m/s |
| Real-time factor (0.09 to 0.19, `docs/STATUS.md`) | timeouts, beacon rate | `sim_slowdown` scales them (R23) |
| ~~Dock pose~~ **placed and confirmed**: bare pocket 0.59 m wide between the cabinet end (x 3.80) and a 9 cm partition (x 4.40 to 4.50), beam clear 2.0 m, robot starts docked | profile, R40, R41 | approach test with the real controller is a validation task (T1223) |

## Open questions

- **Q-27 (owner):** the brief says the dock request is resent in a bounded way; 005-R30 as merged (PR #74) says **no
  resend** after `dock_request_timeout_s` (one `stop` request per idle episode). This spec keeps 005-R30 and bounds only
  the Dock **goal** retries (012-R53). Does the owner also want the `stop` request resent (for instance twice, 30 s
  apart)? Not changed silently.
- **Q-28 (ros-dev, owner):** measured gain 0.94 linear and 0.92 angular on `vacuum_sim_bridge` (the 1.0 assumption was wrong, by 6 to 8 percent). Compensate in the bridge profile or leave it to the closed loop? The beam law is closed-loop, so the default is to leave it; the stuck-detector and speed-cap numbers use commanded speed.
  Open assumption: gain 1.0.
- **Q-29 (owner, architect):** the profile pose is in `map`, but `map -> my_robot_odom` is an identity static transform
  today (003-R30); the dock pose in `map` equals the sim world pose only if the recorded start pose is the origin. Choose:
  the setup script converts world to map with the recorded start pose (012-R42), or the dock is the map origin
  (spec 000 section 8). Also the dock site in the House (sim-operator, 012-R41).
- **Q-30 (answered, PR #84):** beacon protocol: `strength = 1 - d/2`, positive angle = dock on the left, Charging flag at d <= 0.10 m checked once per second, beam 5 cm wide at the sensor and 50 cm at 2 m, 5 cm tall. IA368II has no `charging_base_node` (`myrobot_server` fabricates random values). The exact signal names remain to be read from `DOCK_SCENE_FACTS.md` by T1214.
- **Q-31 (sim-operator, ros-dev):** whether strength reaches `contact_strength` at physical contact, and the stuck
  detector's reaction to the last creep (0.07 m/s is above its 0.05 m/s floor); the criterion may need the scene charging
  signal instead.
- **Q-32 (ros-dev):** sign convention: course positive angle = dock on the left (steer `w = +k * angle`); the IA368II
  placeholder uses `-0.5 * angle`. Fixed by 012-R33 for our bridge; the placeholder is a sink in non-`ia368ii` runs.
- **Q-33 (owner):** the criteria and date for switching the default to `navigator` (T1220), given five days to the
  deadline. Proposal: both conformance runs green and 5 of 5 simulator dockings from 3 start poses.
- **Q-34 (sim-operator):** whether Nav2 can plan from the docked pose. Nav2: `robot_radius` 0.18, `inflation_radius` 0.35, `cost_scaling_factor` 3.0; the pocket centre is 0.295 m from each wall, so the footprint fits with about 0.11 m per side, but the whole pocket is inside the inflation. The robot **starts docked**, so this decides every first `cover_room`: `undock_on_start` is likely needed. The approach pose is in front of the pocket (1.2 m, world (4.100, 4.186), facing +pi/2); validating the approach with the real controller is a task (T1223), not a reason to move the dock.
  dock body); decides `undock_on_start` and the UNDOCK implementation (T1219).
- **Q-35 (ros-dev):** out-of-tree strategies: is `<package>:<executable>` enough, or does the owner want a plugin
  registry (`pluginlib`)? Proposal: the launch argument only (Art. IX.1).
- **Q-36 (sim-operator):** measured real-time factor about 0.125 (`sim_slowdown` about 8): `max_duration_s` 180 s becomes 1440 s of wall time; check that `signal_timeout_s` (wall, 0.6 s) does not make a 10 Hz wall-time beacon look lost.
  time; check that `signal_timeout_s` (wall) does not make the beam look lost.

## Definition of done

- 012-R01 to R24 and R30, R33, R41, R50 to R60 tested; conformance C01 to C22 green for `stub` and `navigator` on Jazzy
  and Lyrical in Docker.
- The simulator run (R31, R32, R40, R61): dock created on a copy of the scene, strength-versus-distance table recorded,
  and the docking run result in `deploy/measurements/dock-live.md` (written from the sim-operator hand-back).
- `dock_strategy` default switched only under Q-33. If not met by 2026-12-03, the delivery keeps `ia368ii` as the default
  and `navigator` is documented as experimental.

## Added 2026-11-29 (owner confirmation of the dock placement)

- **Q-37 (sim-operator):** the dock and the cabinets are not respondable; does the laser (proximity rays) see them? If not, the costmap has no dock or pocket walls and Nav2 plans through them (check_dock_site, 012-R41, then only protects the corridor in the map file).
- **Q-38 (owner, decision pending, recommended yes):** the Kinect sits 1 cm in front of the docking sensor inside the beam (occlusion). Make the Kinect shapes non-detectable for the beam, or move the sensor. The setup script (T1214) applies the choice on the scene copy; `models/myRobot.ttm` is not edited.
