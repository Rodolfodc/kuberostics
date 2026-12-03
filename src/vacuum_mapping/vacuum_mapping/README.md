# vacuum_mapping (Python package)

The importable package of `src/vacuum_mapping`: two lifecycle nodes, file I/O and a CLI at the top level; all decisions in `core/`.

## What it does

The nodes convert messages to `Raster`/`GridView` and call the cores; the file modules read and write nav2 maps and the rooms file so the cores never touch the disk (D-18). See the package-root README for the ROS interface and flow.

## Layout

| File | Role | Main classes/functions | Pure or ROS |
|---|---|---|---|
| `room_segmenter_node.py` | `room_segmenter` node: `/map` to latched `room_labels` and `rooms`, services `segment`, `save` (asks nav2 `map_saver` to write the map, then segments; parameter `maps_dir`; notification `MAP_SAVED`), `set_label`, feeds labeler from markers | `RoomSegmenterNode`, `raster_from_grid`, `main` | ROS glue |
| `exploration_server_node.py` | `exploration_server` node: `Explore` action over Nav2 `NavigateToPose`, latched `explored`, notifications | `ExplorationServerNode`, `grid_view_from_msg`, `spin_resilient`, `main` | ROS glue |
| `map_io.py` | nav2 `map.yaml` + `.pgm` <-> `Raster` (binary P5 only) | `read_map`, `write_map` | pure (files) |
| `rooms_io.py` | `<map>_rooms.yaml` and `room_rules.yaml` <-> dataclasses | `RoomsFile`, `read_rooms`, `write_rooms`, `read_rules` | pure (files) |
| `map_diff_cli.py` | `ros2 run vacuum_mapping map_diff <committed.yaml> <new.yaml> [-o report.md]`; returns 2 when a map cannot be read; never modifies a map | `main` | pure (CLI) |
| `core/` | pure logic, see `core/README.md` | | pure |
| `__init__.py` | empty | | |

## How it works

- `room_segmenter` segments on the `segment` service, after `save`, and once at start-up when `map_file` is set. Without rules it logs a warning and disables automatic labels.
- `exploration_server` creates the `explored` publisher as a plain (non-lifecycle) publisher so the latched value exists as soon as it is configured; every configure republishes false (true only with `map_loaded`).
- `rooms_io` file keys: `map_name`, optional `start_pose_xyyaw`, `next_index`, `rooms` (index, id, label, label_source, centroid, area_m2); human-editable.

## Tests

`test_map_io.py`, `test_rooms_io.py` (files), `test_room_segmenter_node.py`, `test_exploration_server_node.py`, `test_exploration_launch.py`, `test_exploration_kill.py` (nodes); see `../test/README.md`.

## Specs and requirements

003-R10 to R13, R18, R21 to R23, R26, R30 to R34.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `write_map` thresholds | writes occupied 0.65 and free 0.196 (below the unknown grey 205, so `map_server` keeps it unknown) | `read_map` follows the file's own thresholds |
| Rooms file after restart | previous label raster is not stored | `RoomSession` re-seeds by centroid |
| Frames `map`, `base_link` | constants in the exploration node | not parameters |
