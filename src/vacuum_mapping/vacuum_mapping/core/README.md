# vacuum_mapping.core

Pure-Python toolbox of spec 003 (D-18, D-19): no ROS imports, no file, topic or clock access, no global state. Logging goes through an injected `log(str)` callable (default: drop). Results are frozen dataclasses.

## What it does

Pipeline: `RoomSegmenter` (raw labels) -> `RoomTracker` (stable indexes) -> `RoomLabeler` (rule labels), orchestrated by `RoomSession`. `FrontierFinder` and `ExplorationSession` serve exploration. `MapDiff` compares maps. `types.py` is the shared grid layout.

## Layout

| File | Role | Main classes/functions | Pure or ROS |
|---|---|---|---|
| `types.py` | `Raster` (cells, resolution, origin), cell codes `UNKNOWN`/`FREE`/`OCCUPIED`, `Room`, `LabelSource`, `room_id`, `classify_occupancy`, `null_logger` | `Raster`, `Room` | pure |
| `room_segmenter.py` | erosion by half a door width, components as seeds, nearest-seed growth; numpy only | `RoomSegmenter`, `SegmentationMethod`, `erode`, `label_components`, `grow_labels` | pure |
| `room_tracker.py` | keeps room identity: match by overlap (>= `min_overlap` of the new room's area), largest first | `RoomTracker`, `TrackedMap` | pure |
| `room_labeler.py` | weighted vote of observations per room, `min_votes`; tie keeps label; no winner restores default label; user labels untouched | `RoomLabeler`, `Rule`, `Observation` | pure |
| `room_session.py` | state behind the node: segmentation, tracking, labels, persistence, centroid re-seed | `RoomSession` (`segment`, `set_observations`, `set_label`) | pure (writes the rooms file via `rooms_io`) |
| `marker_observations.py` | `/detections_markers` markers (ns `detections_text`) -> observations keyed by marker id | `ObservationBuffer`, `parse_marker` | pure, duck-typed |
| `frontier_finder.py` | frontier cells (free with an unknown 8-neighbour), 8-connected clusters, centroid snapped to a free cell with `robot_radius_m` clearance; order by distance minus `gain_weight * size` | `FrontierFinder`, `Frontier` | pure (uses `vacuum_grid.GridView`) |
| `exploration_session.py` | decisions of frontier exploration | `ExplorationSession`, `ExplorationConfig`, `Step`, `StepKind` | pure |
| `map_diff.py` | divergence of a new map from the committed one, Markdown report | `MapDiff`, `MapDiffReport`, `format_report` | pure |
| `mapping_plan.py` | rules of `mapping.launch.py`: SLAM or `map_file` mode, managed node names, slow-simulator timing, recorded start pose, static TF arguments | `MappingMode`, `mapping_mode`, `managed_nodes`, `slam_timing`, `recorded_start_pose` | pure |
| `__init__.py` | docstring only | | |

## How it works

`ExplorationSession` steps (caller passes `now`, grid, robot position):

| From | Event | To |
|---|---|---|
| not running | `step` | WAIT (`not_running`) |
| any | `now >= deadline` | DONE failure (`timeout`) |
| goal in flight | `frontier_timeout_s` elapsed | CANCEL (`frontier_timeout`, counts a failed attempt) |
| goal in flight | otherwise | WAIT (`goal_in_flight`) |
| no goal | blacklisted/seen above `max_blacklist_ratio` | DONE failure (`blacklist_ratio`) |
| no goal | no frontier left | DONE success (`no_frontier`) |
| no goal | frontier available (the retry target if still present, else the best) | SEND |
| `goal_result` not reached | first failure | same frontier is retried |
| `goal_result` not reached | second failure | frontier blacklisted |
| `goal_result` reached | same frontier reached `max_reaches` times and still a frontier | frontier blacklisted |
| `suspend` (cancel) | | blacklist, counters and clock origin kept; the next `begin` resumes |

The retry/blacklist split is in `_attempt_failed` (`retries` once per the docstring). "frontiers seen" counts distinct frontiers merged within `blacklist_tolerance_m` (0.3 m), blacklisted ones included.

## Tests

One test file per core in `../../test/` (see its README).

## Specs and requirements

003-R09 (frontiers), R10, R11, R32 (exploration), R16, R17 (segmenter), R19, R20 (tracker), R21, R22 (labeler, markers), R23, R30 (rooms file), R34 (map diff).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Segmenter output | 0 for occupied, unknown and unreachable cells | node applies -1 for unknown in `room_labels` |
| UNKNOWN cells for clearance | not obstacles in `FrontierFinder`, otherwise no frontier could qualify | do not change without updating tests |
| `Raster` vs `GridView` | duplicated cell arithmetic pinned by `test_grid_conventions.py` | change both |
| No scipy/OpenCV | erosion is shifted comparisons, flood fills are breadth-first | keep (Q-16 unresolved) |
