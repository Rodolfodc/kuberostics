# 012: Plan

Requirements are in `spec.md` (IDs `012-Rxx`, decisions D-37 to D-41, questions Q-27 to Q-36). Diagram:
`docs/diagrams/f6-dock-flow.mmd` (rendered in `docs/diagrams/render/`).

## Architecture in one picture

```
behaviour_server (IA368II, mode 0.2 s) ──▶ supervisor ──(Dock goal, DOCKING submode)──▶ dock_server  (D-38)
                                                                                           │  │
                          Nav2 phase 1: NavigateToPose ◀───────────────────────────────────┘  │ beacon phase 2
                          controller_server ─▶ mux/nav (60)                                     ▼
my_robot_charging_base_node ─▶ /myRobot/charging_base/{strengthSignal,relativeAngle} ─▶ dock_server ─▶ mux/docking (40)
 ▲  (float signals)                                  ▲ also read by behaviour_server (> 0.8 gives CHARGING, D-39)
 │                                                   └── myrobot_server outputs remapped to legacy sinks (D-41)
dock object in the scene copy (Lua script: wedge, 1 - d/2, bearing)         autodocking_server ─▶ legacy/docking_cmd_vel (sink)
```

`twist_mux` stays the only publisher on `/myRobot/cmd_vel` (D-03). The strategy is a plug-in at one point only: the
node behind `dock_server`.

## Packages and files

| Package | Content | Owner |
|---|---|---|
| `vacuum_interfaces` | `action/Dock.action`; `Submode` constant `DOCKING` | ros-dev |
| `vacuum_dock` (new) | `core/` pure toolboxes (below), `dock_phases.py` (pure phase machine), `dock_stub.py` and `dock_navigator.py` (thin lifecycle nodes), `launch/dock.launch.py` (alone, fake beacon and mux), `config/strategies.yaml`, `config/dock_navigator.yaml` | ros-dev |
| `vacuum_sim_bridge` | `my_robot_charging_base_node` and its pure core `beacon_core.py`; `robot_profile.py` gains `dock_block()`; `config/robots/*.yaml` gain the `dock.*` keys | ros-dev |
| `vacuum_supervisor` | rows of 012-R50 to R58 in `SubmodeMachine`; Dock action client in the node | ros-dev |
| `vacuum_bringup` | `skeleton.launch.py` arguments `dock_strategy`, `beacon`; remaps; `lifecycle_core.yaml`, `node_classification.yaml` | ros-dev |
| `vacuum_contract_tests` | `test_dock_conformance.py` and its fake world (`dock_world.py`) | ros-dev |
| `tools/sim_bench/` | `dock_scene_setup.py`, `dock_beacon.lua`, live docking run | sim-operator |

`strategies.yaml`:

```yaml
stub:      {package: vacuum_dock, executable: dock_stub}
navigator: {package: vacuum_dock, executable: dock_navigator, params: dock_navigator.yaml}
# ia368ii: no dock_server (D-05 stays); any other name is "<package>:<executable>"
```

Provisioning a new strategy on the robot (owner decision c): add a ROS 2 package with one executable that implements the
contract (a `LifecycleNode`, the action, the closed set of phases), build it in the workspace, run the conformance suite
with `DOCK_STRATEGY_UNDER_TEST=<package>:<executable>`, then `dock_strategy:=<package>:<executable>`. No change to the
supervisor, the mux or `lifecycle_core.yaml` is needed, because the node name is fixed.

## Reuse of the course autodocking code (evaluation, D-40)

Source: `temp/autodocking.py`, 1686 lines (the generator's module files are not in the checkout). The owner's doubt is
**mostly right**: the file is a complete robot behaviour (clean, search, return, dock, undock) written for a robot with
no map, no Nav2, no orchestrator and a quirky bridge. A dock *strategy* inside this system needs about a tenth of it.
Judged against D-18 to D-20 (a toolbox class only computes; the caller decides policy).

| Course class or function | Verdict | Reason | In the new code |
|---|---|---|---|
| `clamp`, `wrap_pi`, `to_dock_frame` (geometry) | **Port as is** | pure, tiny, exactly what the approach pose and the dock frame need | `core/geometry.py` (use `math`, drop numpy) |
| `ApproachBehaviour.step(snap)` (P control on the beacon angle, rotate in place beyond `align_rad`, slow down with strength) | **Port, narrow** | the core of phase 2. It takes a `Snapshot` today; it shall take `(angle, strength)` and a config dataclass, and return `(v, w)` with no `cmd_scale` | `core/beam_approach.py` `BeamApproach` |
| `rotate_toward` (closed-loop turn in place, creep floor 0.3 rad/s because tiny wheel speeds do not overcome static friction) | **Port as is** | pure; the friction floor is a measured fact of the course scene, to re-check on our bridge | `core/geometry.py` |
| `TimedManeuver` (list of (command, duration) steps) and the REACQUIRING recipe (spin to the last-seen side 4 s, reverse 1.5 s, spin the other way 6 s) | **Port the class, re-check the recipe** | pure and tiny; the recipe is tuned for the course scene | `core/timed_maneuver.py` |
| the strength-progress watchdog inside `_approaching` (best strength so far, `approach_progress` 0.015, stall 8 s, contact stall 12 s) | **Extract into a class** | it is the only detector of "blocked" while the front has no sensor; today it is inline in a state method | `core/progress_watchdog.py` `ProgressWatchdog` |
| `Navigator.goto/face` (turn first, then drive; reverse when a near target is behind) | **Optional** | useful for UNDOCK and the lateral search; Nav2 does the rest. Port only when T1219 needs it | `core/` later |
| `SignalMonitor` | **Rewrite** | mixes the beacon with `gt_pose`, proximity, bumper, odometry quirks; we need only staleness and "0.0 means no beam" | `core/beacon_filter.py` `BeaconFilter` (50 lines) |
| `DockingStateMachine` | **Rewrite, small** | its states (CLEANING, SEARCHING, RETURNING, UNDOCKING...) are a whole robot; ours are phases of one goal (`dock_phases.py`) | `DockPhaseMachine` |
| `BatteryPolicy`, battery thresholds, `manual_off_cooldown_s`, `docking_mode` topic | **Do not port** | policy of when to dock: the orchestrator (0.25) and the supervisor (005-R30) own it; also the course battery is 0 to 100 and IA368II's is 0 to 1 | none |
| `RoombaCleaner`, `AvoidManeuver`, `WanderBehaviour`, `SweepBehaviour` | **Do not port** | cleaning and a random-walk beam search: `coverage_server` and Nav2 clean, and our map gives a first approach (the sweep search found the dock 0 of 4 times in the course scene, `temp/docs/autodocking.md`) | none |
| `BreadcrumbTrail`, `ReturnToDock`, `Navigator` return logic | **Do not port** | they replace a map; Nav2's planner replaces them | none |
| `StuckDetector`, `EscapeManeuver`, `StuckGuard`, `TrapMemory` | **Do not port** | duplicate `stuck_detector`, `escape_server` and the costmap (spec 005); the supervisor already routes a `StuckEvent` (001-R07, 012-R54) | none |
| `StatusReporter` | **Rewrite** | D-20 telemetry and logging conventions of this repository | node telemetry |
| `cmd_scale`, `odom_v_scale`, `odom_w_scale`, `use_ground_truth` | **Do not port** | quirks of the course bridge and odometry; our bridge takes m/s and TF gives the pose. Any residual gain is fixed in the bridge profile (Q-28) | none |

Numbers carried as defaults, all marked "from the course scene, re-measure": `k_angle` 1.6, `w_max` 1.0, `align_rad`
0.55, `v_approach` 0.20, `v_creep` 0.07, `slow_strength` 0.70, `contact_strength` 0.93, `approach_stall_s` 8,
`dock_stall_s` 12. Facts carried as requirements: rear bumper only, front blind zone below 0.10 m (the final creep is
therefore driven by the beam alone, and the NavigateToPose phase ends at the approach pose, 1.2 m away).

Provenance: each ported file carries a one-line comment naming the source class and the course work (the owner's own
code, so no licence issue; the file path is outside the repository and is cited, not copied).

Result: about 150 lines ported plus tests, against 1686 in the source. This is a smaller and safer yield than the owner
may have hoped, and it is the honest one: the value of the course work for this spec is its **facts and tuned numbers**
(beam shape, strength law, blind zone, stall timings) more than its code.

## The default strategy `dock_navigator` (phases)

`DockPhaseMachine` (pure; inputs: time, pose in the dock frame from TF, `BeaconFilter` output, Nav2 state; outputs:
phase, `Twist` or none, Nav2 request, result). Every phase has a bound (012-R08), scaled by `sim_slowdown`.

| Phase | Entry | Behaviour | Exit |
|---|---|---|---|
| (check) | goal arrives | beam valid and above `contact_strength`: `ALREADY_DOCKED` (012-R11) | next |
| `APPROACH_NAV` | pose is not on the beam axis near the dock | `NavigateToPose` to `dock.approach_distance_m` along the axis, facing the dock; Nav2 unavailable within `nav_wait_s` (5 s): skip if the beam is already valid, else `NAV_UNAVAILABLE` | arrived within `dock.arrival_radius_m` (or beam seen earlier), Nav2 result received or cancel confirmed (012-R06); Nav2 failure: `NAV_FAILED` (the supervisor retries, 012-R53) |
| `ALIGN` | at the approach pose | `rotate_toward` the dock bearing (from the pose, or from the beam angle when valid) | aligned within tolerance |
| `BEACON` | beam valid | `BeamApproach` steering; speed tapers to `v_creep`; `ProgressWatchdog` runs | contact criterion for `contact_hold_s` goes to `DOCKED`; beam lost goes to `REACQUIRE`; stall goes to `REACQUIRE` (blocked, reverse first) |
| `REACQUIRE` | beam lost or stall | `TimedManeuver` (spin, reverse, spin); one lateral probe at `lateral_offsets_m` (+-0.15, +-0.30 m, perpendicular to the axis, from the approach pose) before giving up | beam valid returns to `BEACON`; recipe exhausted ends `NO_BEAM` or `BLOCKED` |
| `SETTLE` | contact criterion first met | zero `Twist` then silence (012-R12) | `contact_hold_s` elapsed goes to `DOCKED` |
| `DOCKED` | settled | result `success = true`, silent | goal ends |
| `UNDOCK` | goal command UNDOCK | straight reverse `dock.undock_distance_m` at `v_creep` (rear bumper is the only contact sensor; the corridor behind is the free beam axis by 012-R41) | distance reached; any rear contact ends it |

A random walk is **not** used anywhere: a miss of the beam ends in `NO_BEAM` and the supervisor's bounded retry, which
re-enters through Nav2 (a better restart than a random start).

The node publishes `Twist` at 20 Hz in `BEACON`, `ALIGN`, `REACQUIRE`, `UNDOCK` (above the 0.5 s mux timeout, with
margin), nothing otherwise.

## Supervisor rows (amendment A3, 012-R50 to R58)

Added to plan 001 and 005 (applied by the architect after approval; ros-dev implements and tests the same rows):

| State | Event | Action | New state |
|---|---|---|---|
| NONE / COVERING | mode AUTODOCKING, submode NONE (level-triggered, 012-R50), lock off, attempts left, `dock_goal_enabled` | cancels `cover_room` (001-R21), sends DOCK goal | DOCKING |
| DOCKING | mode AUTODOCKING to CHARGING, or CHARGING to CHARGED | nothing (D-39) | DOCKING |
| DOCKING | Dock result `success` | INFO `DOCKED` | NONE |
| DOCKING | Dock result failure, attempts left | waits `dock_retry_delay_s`, sends a new DOCK goal | DOCKING |
| DOCKING | Dock result failure, attempts exhausted | ERROR `DOCK_FAILED`; no further goal in this episode | NONE |
| DOCKING | mode CLEANING, IDLE or unknown | cancels the goal | NONE |
| DOCKING | `StuckEvent` | cancels the goal, sends `escape` | ESCAPING (resume DOCKING) |
| ESCAPING | escape succeeded; mode AUTODOCKING, CHARGING or CHARGED and resume is DOCKING, or the mode became AUTODOCKING during an escape that began in CLEANING | new DOCK goal, one attempt counted | DOCKING |
| DOCKING | Dock feedback older than `dock_feedback_stale_s` | cancels the goal, one failed attempt | DOCKING or NONE |
| any | `dock_goal_enabled` false | rows as before this spec (012-R57) | - |

The attempt counter resets when the mode leaves {AUTODOCKING, CHARGING, CHARGED} (a new episode). The `stop` request of 005-R30 is
unchanged (Q-27).

## Wiring in `skeleton.launch.py` (012-R20 to R23)

- `dock_strategy` (default `ia368ii`) and `beacon` (default `ia368ii`) arguments; a pure helper
  `resolve_dock_strategy(name, registry)` returns the package, executable and parameter file, or raises with the list
  of names (unit-tested without launching).
- `dock_strategy != ia368ii`: remap the `autodocking_server` `/myRobot/cmd_vel` output to
  `/myRobot/legacy/docking_cmd_vel` (the IA368II launch already remaps it to `mux/docking`, D-05; the skeleton replaces
  that remap), add `dock_server` to `lifecycle_core.yaml` (the list stays static: with `ia368ii` the manager cannot
  list a node that is not launched, so the launch writes the list with and without it, as the sequencer already does
  for `managers`), set `dock_goal_enabled` true.
- `beacon:=sim`: start `my_robot_charging_base_node`; remap the `strengthSignal` and `relativeAngle` outputs of
  `myrobot_server` to the legacy sinks. `skeleton.launch.py` starts each IA368II node by itself and already gives each
  executable its own remaps in the dict `IA368II_REMAPS` (`cleaning_server` to the D-04 sink, `autodocking_server` to
  `mux/docking`, D-05; read on 2026-11-29). The new remaps are added to the `myrobot` entry (and the `autodocking_server`
  entry changes to the `legacy/docking_cmd_vel` sink when the strategy is not `ia368ii`). They must stay **node-scoped**:
  a group-wide `SetRemap` would also point `behaviour_server` at the sink, which defeats D-41. The IA368II names are
  absolute topic names, so the remap applies on the publisher only. Whether `myrobot_server` uses those names without a
  namespace trick was read in the code (absolute names, `myrobot_server.py` lines 63-65); the remap itself is unverified
  until T1211 runs it.
- The `dock.*` block is read by the helper and passed to `dock_server` as parameters.

## Scene dock (012-R40 to R42)

1. `tools/sim.sh start` copies `scene_house.ttt` to `.sim/scene-<port>.ttt` (already done; the original is never opened for
   writing). `dock_scene_setup.py` connects to that running copy over the Remote API.
2. It reads the `dock` block through the pure helper (never duplicates the numbers).
3. The dock model `/chargingBase` is already placed by the sim-operator work (PR #84: world (4.100, 5.386, 0.050), yaw
   -180 deg, beam along world -y, not respondable). The setup script verifies it against the profile (creating a plain
   box at the profile pose only when it is missing), installs a child simulation script (`sim.addScript`, Lua, text from
   `tools/sim_bench/dock_beacon.lua`) that each step (a) gets the pose of `dock.sensor_path`, (b) computes `d` and the
   bearing in the beam origin frame, (c) writes `<h>StrengthSignal` and `<h>RelativeAngle` float signals (`1 - d/range`
   and the bearing in the sensor frame, +x forward, positive left) or 0.0 outside the wedge, and applies the Q-38 choice
   (Kinect shapes non-detectable). API names for scripts come from `dock_scene_inspect.py`: **unverified until run**.
4. It runs `check_dock_site` on a saved map when given (R41), prints the YAML block and the world-to-map conversion
   (R42), saves `.sim/house_dock.ttt` and exits. `SCENE_SRC=.sim/house_dock.ttt tools/sim.sh start` then starts the
   dock scene. `scene_house.ttt` is untouched.
5. If the course scene's base model can be extracted (sim-operator, Q-30), the setup script instantiates that model
   instead of the box and only moves it to the profile pose; the box stays as a fallback.

## Testing strategy

- Pure cores first, with pytest and no ROS: geometry, `BeamApproach`, `BeaconFilter`, `TimedManeuver`,
  `ProgressWatchdog`, `DockPhaseMachine` (a table-driven run on the fake world), `dock_block`/`approach_pose`,
  `check_dock_site`, `beacon_core`, `resolve_dock_strategy`, the supervisor rows.
- The conformance suite is written **before** any strategy (red), then the stub makes it green, then the navigator
  (Art. IV.2). The same file is the acceptance test of a third-party strategy.
- The fake world (`dock_world.py`) is shared by the node tests, the conformance suite and `dock.launch.py`
  (Art. III.1, R24). It is a 2D kinematic model with the course beam law; it is not a physics claim.
- Simulator runs are local and marked: strength-versus-distance table, 5 dockings from 3 start poses, the
  stuck-detector interaction, the wheel gain (Q-28).

## Schedule and cut line (today 2026-11-29, deadline 2026-12-04 23:59)

Order of delivery (Art. IX.1):

1. **Day 1 to 2:** contract batch (T1201), `Dock.action`, conformance suite red, `dock_stub`, supervisor rows,
   launch selector with `ia368ii` default. Everything is safe: nothing changes while `dock_strategy:=ia368ii`.
2. **Day 2 to 3 (parallel, sim-operator):** measurements, `dock_scene_setup.py`, the beacon bridge. First live check:
   `dock_strategy:=ia368ii beacon:=sim` (the placeholder controller steering on the real beam, which proves the
   beacon and the remaps).
3. **Day 3 to 4:** `dock_navigator` beam phase from a pose in the beam, then the Nav2 phase.
4. **Day 4 to 5:** live docking run, then the default switch (Q-33) or the documented fallback.

Cut line, in order: (1) UNDOCK (T1219) and `undock_on_start`; (2) the Nav2 phase of the navigator (the robot is placed
or driven into the beam; the beam phase alone still docks); (3) `dock_navigator` as default (keep `ia368ii`); (4) the
real beacon and scene dock stay, because without them nothing about docking can be validated. The contract, the stub
and the conformance suite are never cut: they are what makes the strategy pluggable.

## Placement facts (2026-11-29, owner-confirmed, sim-operator PR #84)

Dock beam origin world (4.100, 5.386), beam axis -y, robot docked front-first at (4.100, 5.216) facing +pi/2 with the
docking sensor 0.080 m from the beam origin; approach pose at 1.2 m: (4.100, 4.186), facing +pi/2. Wall pocket 0.59 m
wide (cabinet end x 3.80, 9 cm partition x 4.40 to 4.50), centre 0.295 m from each wall; Nav2 `robot_radius` 0.18,
`inflation_radius` 0.35: margin about 0.11 m per side, the pocket is wholly inflated. The robot starts docked, so UNDOCK
and the first plan from the dock are on the main path, not optional. Wheel gain 0.94 linear and 0.92 angular, real-time
factor about 0.125.

## Risks

| Risk | Mitigation |
|---|---|
| Nav2 cannot plan from or near the dock (inflation) | UNDOCK, `undock_on_start`; Q-34 measured early |
| The beam is thin; a 0.15 m Nav2 tolerance may miss the 0.30 m wedge at the approach pose | approach pose 1.2 m away, lateral probes, `NO_BEAM` goes to a supervisor retry through Nav2 |
| The remap of `myrobot_server` outputs is not reachable through the upstream launch | read T1211 first; fall back to the owner's choice, never silent |
| Strength noise or latency at the real-time factor 0.09 | `signal_timeout_s` check (Q-36), `sim_slowdown` |
| `vacuum_sim_bridge` wheel gain not 1.0 | measured by the sim-operator (Q-28), corrected in the profile |
| Spec 011 not merged | the dock block can live in `vacuum_dock/config/dock.yaml` with the same keys (D-37) |
| Five days left | the cut line above; `ia368ii` stays the default |
