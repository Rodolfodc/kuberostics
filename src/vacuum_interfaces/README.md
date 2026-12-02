# vacuum_interfaces

The `.msg`, `.srv` and `.action` definitions of the vacuum robot. It has no Python or other implementation.

## What it does

Single home of our own interfaces (Art. I: a new interface enters `specs/000-system/contracts/topics.yaml` and this
package in the same commit). Built with `rosidl_generate_interfaces` (`CMakeLists.txt`, dependencies
`builtin_interfaces`, `geometry_msgs`, `std_msgs`; `package.xml` declares the package). Used on the robot, the cloud
Pod (`OffloadStatus`) and in tests. Drafts and rationale: `specs/000-system/contracts/interfaces.md`.

## Layout

| Path | Role |
|---|---|
| `msg/` | `Submode`, `StuckEvent`, `Notification`, `OffloadStatus`, `Room`, `RoomArray` |
| `srv/` | `SetRoomLabel` |
| `action/` | `Escape`, `CoverRoom`, `Explore` |
| `CMakeLists.txt`, `package.xml` | rosidl generation list and dependencies (every new file must be added to the list) |

## Interfaces

Producers and consumers found in `src/vacuum_*` (no other consumer is claimed; `topics.yaml` lists the owners).

| Interface | Content | Produced by | Consumed by |
|---|---|---|---|
| `msg/Submode` | `stamp`, `mode` (last orchestrator mode), `submode` (NONE, EXPLORING, COVERING, GOTO_ROOM, ESCAPING, ESCAPE_FAILED, DOCKING), `reason`; topic `/myRobot/behaviour/submode` | `supervisor` | no node in `src/vacuum_*` subscribes (logs, UI, rosbag); `GOTO_ROOM` has no producer in the code |
| `msg/StuckEvent` | `stamp`, `cause` (`NO_PROGRESS`, `BUMPER`), `pose` on the map, `scan_ranges` copy; `/myRobot/stuck` | `stuck_detector` (real in `vacuum_coverage`, stub in `vacuum_stubs`) | `supervisor`, `cloud_sync` (spool); also the `Escape` goal field |
| `msg/Notification` | `stamp`, `severity` (INFO 0, WARN 1, ERROR 2), `source`, `code`, `text`; `/myRobot/notifications` | `supervisor`, `exploration_server`, `detection_selector`, `cloud_sync`, `lifecycle_sequencer` | no subscriber in the code (user-facing) |
| `msg/OffloadStatus` | circuit-breaker `state` (CLOSED 0 cloud, OPEN 1 local, HALF_OPEN 2), cloud age, counters of forwarded and dropped responses, transitions; `/myRobot/perception/offload_status` at 1 Hz | `detection_selector` | no subscriber in the code |
| `msg/Room` | `index` (from 1), `id` (`room_%02d`), `label`, `label_source` (DEFAULT, RULE, USER), `centroid`, `area_m2` | `room_segmenter` (inside `RoomArray`) | via `RoomArray` |
| `msg/RoomArray` | `header` (frame map), `rooms[]`; `/myRobot/map/rooms` latched | `room_segmenter` | no subscriber in the code |
| `srv/SetRoomLabel` | request `id`, `label`; response `success` (false for an unknown id), `message`; `/myRobot/rooms/set_label` | `room_segmenter` (server) | users/tools |
| `action/Escape` | goal `StuckEvent event`, `timeout_s`; result `success`, `duration_s`, `strategy` ("scripted" or "rl"); feedback `elapsed_s`; `/myRobot/escape` | `escape_server` (real or stub) | `supervisor` (client) |
| `action/CoverRoom` | goal `room_id` (empty = current room), `passes`; result `success`, `covered_ratio`; feedback `covered_ratio`; `/myRobot/cover_room` | `coverage_server` (real or stub) | `supervisor` (client; sends empty room, 1 pass) |
| `action/Explore` | goal `timeout_s` (0 = parameter `explore_timeout_s`); result `success`, `frontiers_done`, `frontiers_blacklisted`, `duration_s`; feedback `frontiers_remaining`, `elapsed_s`; `/myRobot/explore` | `exploration_server` | `supervisor` (client) |

## How it works

Constants (`Submode.EXPLORING`, `StuckEvent.NO_PROGRESS`, `Notification.WARN`, ...) are part of the contract.
Comments in the files cite requirement IDs (003-R19, R20, R23, R25, R31; 009a R05 to R07).

## Tests

None here. `vacuum_contract_tests` checks the types against `topics.yaml`; consumers' tests build against these types.

## Specs and requirements

000 (contract, D-01, D-02), 001, 003, 005, 009a.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| New or changed field | breaks every node and the contract tests | change `topics.yaml` and the file in the same commit; one contract change in flight |
| `geometry_msgs/Pose2D` | absent in Lyrical (D-17) | not used; check types on both distros |
| `Escape.Result.strategy` | compares scripted vs RL | set it in every server |
