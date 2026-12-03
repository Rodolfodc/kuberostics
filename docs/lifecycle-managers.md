# Lifecycle managers and node classification (D-26, 005-R35 to R39)

Diagram: `docs/diagrams/lifecycle-managers.mmd` (rendered in `docs/diagrams/render/lifecycle-managers.svg`, shown in
`docs/architecture.md`, section 10). This page describes what `src/vacuum_bringup/launch/skeleton.launch.py` and the
manager configs in `src/vacuum_bringup/config/` do on the integration branch (2026-11-29).

## The idea in a few lines

A ROS 2 lifecycle node has states (unconfigured, inactive, active, finalized). A **lifecycle manager** drives many nodes
through those states in a fixed order, so the robot never has half of its nodes active. We use that for every node that
holds something a manager must control: drivers, publishers that must stop, timers, action servers with goals in
flight, the Nav2 servers.

We keep three managers of our own, plus the unchanged IA368II one (D-09, Q-09):

1. `lifecycle_manager_core` (`config/lifecycle_core.yaml`, `bond_timeout: 0.0`, `service_timeout: 60.0`):
   `stop_guard`, `coverage_server`, `escape_server`, `stuck_detector`, `supervisor`, in this order. `stop_guard` comes
   up first (the safety net exists before anything can move), the `supervisor` last (it sends goals as soon as it is
   active). The stub or the real `coverage_server`, `escape_server` and `stuck_detector` run under the same names, so
   the list does not change with `real_coverage` or `real_nodes`. `autostart` is true in the YAML and forced to false by
   the launch when `with_sequencer:=true`.
2. `lifecycle_manager_nav` (`config/lifecycle_nav.yaml`, `autostart: false`, `bond_timeout: 0.0`):
   `controller_server`, `planner_server`, `bt_navigator`. Launched by the skeleton only with `nav:=true`.
   `bond_timeout` is 0.0 on purpose: the sequencer checks the managers only at startup (005-R36), so a bond break at
   run time would reset the Nav2 nodes while the sequencer still reports ALL_ACTIVE, and a 4 s bond can break
   spuriously on a loaded runner or the slow simulator. A dead Nav2 node is safe anyway (no goal, the mux input times
   out). The manager that `nav.launch.py` starts on its own (without the sequencer) also has `bond_timeout: 0.0`.
3. `lifecycle_manager_optional` (`config/lifecycle_optional.yaml`, `autostart: false`): cloud and MQTT nodes. Its
   node list is empty, and a Nav2 `lifecycle_manager` with `node_names: []` aborts at startup, so **the skeleton does
   not launch it** and the sequencer does not list it. Its failure would never affect the first two (Art. VII).
   Note: `vacuum_detection/launch/detection.launch.py` (with its default `with_manager:=true`) starts its **own**
   manager with the same name, `autostart: true`, for the detection chain (`detector_local`, `detection_selector`,
   `image_throttle` with `offload:=true`, `projector` with `with_projector:=true`). It is a separate launch; the two
   must not run with nodes at the same time.

### Who starts the managers, and in which order

- **`with_sequencer:=false` (default today):** no ordering between managers. `lifecycle_manager_core` autostarts.
  With `nav:=true` the include of `nav.launch.py` brings its own `lifecycle_manager_nav` with `autostart: true`, which
  starts the Nav2 nodes on its own, unordered with the core.
- **`with_sequencer:=true`:** the plain node `lifecycle_sequencer` starts the managers that have nodes, in order
  core, then nav (with `nav:=true`; without it the sequencer's `managers` parameter is overridden to
  `[lifecycle_manager_core]`). Each manager starts only when the previous one reports `is_active`, or is declared
  failed after `manager_startup_timeout_s` (30 s) (005-R35).

### Startup rules of the sequencer (005-R35, R36; `vacuum_bringup/manager_sequencer.py`)

- **Skipped managers:** a non-core manager that is live but reports an empty `node_names` is skipped (step outcome
  SKIPPED, no new state). An unreachable manager counts as having nodes, so the normal path reports its failure.
- **Lost reply, grace poll:** if the startup command gets no reply within `manager_startup_timeout_s`, the sequencer
  polls `is_active` for `reply_grace_s` (5 s, a constructor argument, not a public parameter) before calling it a
  failure. A reply with `success=false` is not second-guessed, except after a resend (below).
- **Resend once, only when nothing is in transition:** if the manager is still not active after the grace poll, the
  sequencer asks every node of the manager for its state. If none is past `unconfigured` (an unreachable or finalized
  node counts as not in transition), it resends the startup command **once**, with the same budget and grace poll. If
  any node is in transition (`inactive`, `active` or mid-transition), the first command is probably still being
  served: it does **not** resend (a second command would hit active nodes and be refused) and waits up to
  `manager_startup_timeout_s` more for `is_active`.
- **Refused resend:** if the resent command is answered `success=false`, the sequencer polls `is_active` once more
  for `reply_grace_s`, and counts the manager as active if it is (the first command got through).
- **Worst case per manager:** `2 * (manager_startup_timeout_s + reply_grace_s)` = 2 * (30 + 5) = **70 s**, plus the
  bounded probes (the `node_names` read and one `get_state` per node, 2 s each, and the `has_nodes` read before the
  first command). The grace polls and the resend are skipped once shutdown was requested.
- **Failure rules:** core failure: nothing else is started (FAILED_CORE, ERROR `CORE_START_FAILED`); nav failure: the
  nav manager is reset and each node still active is deactivated one by one (DEGRADED_NAV, WARN `NAV_UNAVAILABLE`);
  optional failure: ignored (DEGRADED_OPTIONAL, WARN `OPTIONAL_UNAVAILABLE`). If `stop_guard` stops being active at
  run time (confirmed with `get_state` every `stop_guard_poll_period_s`, 1 s), nav is paused and its nodes deactivated
  (ERROR `STOP_GUARD_LOST`).
- **Lost deactivation reply:** confirmed with one `get_state` call (2 s); OK if the node is no longer active.

### Shutdown (005-R37)

Reverse order of the managers whose startup was attempted (nav, then core; optional when it was started), within
`manager_shutdown_timeout_s` (15 s; unused time rolls over to the next manager); a failed stop does not prevent the
next. A skipped or not-launched manager is not shut down. The core manager deactivates its nodes in reverse order, so
`stop_guard` is the last to go down. If the sequencer dies after startup, the robot keeps running (the managers are
independent) and the ordered shutdown is no longer guaranteed; the supervisor log of that event required by 005-R37 is
**not implemented** (T533).

Telemetry: `/myRobot/telemetry/lifecycle_sequencer` (1 Hz; keys in `contracts/topics.yaml`).

## Which nodes are lifecycle and which are plain, and why (D-26)

| Node | Kind | Why |
|---|---|---|
| `stop_guard`, `supervisor`, `stuck_detector`, `escape_server`, `coverage_server` | lifecycle, `lifecycle_manager_core` | They hold timers, publishers and action servers that must be configured and stopped in order |
| `room_segmenter`, `exploration_server` (`vacuum_mapping`) | lifecycle, **no manager yet** | Implemented; `exploration_server` runs alone from `exploration.launch.py` (autostart). Neither is in `lifecycle_core.yaml` nor started by the skeleton until T316 |
| `odom_tf_bridge` | lifecycle (planned) | Not implemented: the `vacuum_sim_bridge` odometry node broadcasts the odometry TF (D-27) |
| `planner_server`, `controller_server`, `bt_navigator` | lifecycle, `lifecycle_manager_nav` | Nav2 nodes; `controller_server` publishes velocity and must stop before the core goes down |
| `detector_local`, `detection_selector`, `image_throttle`, `projector` | lifecycle, the `lifecycle_manager_optional` of `detection.launch.py` (or that launch's own `autostart:=true` with `with_manager:=false`) | Perception may fail without affecting the robot (Art. VII); not part of the skeleton |
| `cloud_sync` (MQTT dock sync and weights download) and other cloud nodes | lifecycle, `lifecycle_manager_optional` (spec 009b, on `main`; only with `cloud:=true`, the launch overrides `node_names`) | Network resources that may fail without affecting the robot (Art. VII); a worker thread and a spool file to stop and keep consistent on deactivate (009b-R08) |
| `dock_pose_estimator`, `dock_monitor` (`vacuum_dock`, spec 012) | lifecycle, `lifecycle_manager_core` (names appended by the launch with `dock_strategy`) | Same reasons as the other core nodes; they only publish poses and telemetry, never motion |
| `docking_server` (stock `opennav_docking`, strategy `opennav`) | lifecycle, `lifecycle_manager_nav` (appended for `opennav`, needs `nav:=true`) | Third-party Nav2 server on `mux/docking`; a strategy that needs the dock goal cannot start without the nav manager |
| `behaviour_server`, `myrobot`, charging and IA368II `autodocking_server` | lifecycle, IA368II `lifecycle_manager` | Third-party, unchanged (Art. II) |
| `lifecycle_sequencer` | **plain** | It only orchestrates the managers and has nothing to configure, activate or clean up. Making it a lifecycle node would need a manager for the manager |
| `twist_mux`, stock 2025S2 `my_robot_cmd_vel_node` (wheel bridge of `my_robot_pkg`), `teleop_twist_keyboard` (node `teleop_keyboard`) | **plain**, third-party | Not ours to change (Art. II); started by the launch file |
| `my_robot_scan_node`, `my_robot_vision_node`, `my_robot_cmd_vel_node`, `my_robot_odometry_node` of `vacuum_sim_bridge` (our replacements; same names as the stock nodes, only one set runs) | **plain**, ours (D-27; exception proposed, awaiting the project owner) | Same-name drop-ins of the plain 2025S2 bridges: no manager configures the stock ones, and a lifecycle version would no longer be a drop-in. They hold a ZeroMQ connection, which D-26 would normally put under a manager; the exception is accepted because the connection is re-established on the next call after any error (`src/vacuum_sim_bridge/README.md`). Listed in `node_classification.yaml` |
| `map_tf_static` (`tf2_ros` `static_transform_publisher`, `map_tf.launch.py`) | **plain**, third-party | One static transform, nothing to control. Not yet listed in `node_classification.yaml` (follow-up for ros-dev); `test_node_classification.py` checks only the nodes declared directly in `skeleton.launch.py`, not those of included launches, so it does not catch this |
| one-shot bootstrap glue, tools | **plain** | No controllable state |

Rule (D-26): a node is a lifecycle node when a manager must configure, activate, deactivate or clean up something it
holds; it may be a plain node when it only orchestrates managers or is pure glue with no controllable state. Any other
plain node must be added to this table with its reason (005-R39).

## Order

- Startup: plain third-party nodes and the IA368II group (launch) -> sequencer -> core (`stop_guard` first,
  `supervisor` last) -> nav (with `nav:=true`) -> optional (when it has nodes).
- Shutdown: optional (when started) -> nav -> core (`stop_guard` last).
- Without the sequencer there is no order between managers (see above).
