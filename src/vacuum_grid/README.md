# vacuum_grid

Shared occupancy-grid toolbox: pure Python (numpy only, no ROS) so mapping, docking and coverage can share grid arithmetic without depending on each other (Art. III.1).

## What it does

- Provides `GridView`, a read-only view of a three-class occupancy array (UNKNOWN -1, FREE 0, OCCUPIED 100) with world/cell conversion and obstacle inflation.
- Only computes (D-19): no publishing, no policy. Nothing runs on its own: there is no node, launch or config.
- Declared as `exec_depend` by `vacuum_mapping` (used by `FrontierFinder`) and `vacuum_dock`. `vacuum_coverage` does not depend on it (it uses `vacuum_mapping` rasters).

## Layout

| Path | Role | Main classes/functions | Pure or ROS |
|---|---|---|---|
| `vacuum_grid/grid_view.py` | the whole library, see `vacuum_grid/README.md` | `GridView` | pure |
| `test/test_grid_view.py` | pytest suite | 003-R09 tests | pure |
| `setup.py`, `setup.cfg` | ament_python install, no entry points, no launch | | build |
| `package.xml` | only `python3-numpy` (exec) and `python3-pytest` (test) | | build |
| `resource/vacuum_grid` | empty ament index marker | | build |

## How it works

- Conventions equal `vacuum_mapping.core.types.Raster`: row 0 is the lowest y, column 0 the lowest x; `cell_to_world` returns the cell centre; `world_to_cell` floors and may return out-of-grid indexes.
- `inflated_obstacles(radius_m, include_unknown=False)` marks cells within a Euclidean disk around OCCUPIED cells; UNKNOWN cells inflate only on request, so free cells next to unknown space stay usable for frontiers. The grid border is not an obstacle.
- The equality with `Raster` is pinned by `vacuum_mapping/test/test_grid_conventions.py`.

## Tests

| File | Covers | Requirement IDs |
|---|---|---|
| `test/test_grid_view.py` | cell centre, floor conversion, out-of-range, round trip, bad input, inflation (zero, disk, border, unknown, no mutation, oversize radius) | 003-R09 |

Run: `cd src/vacuum_grid && python3 -m pytest -q test` (existing README command). In containers: `scripts/test-docker.sh [jazzy|lyrical]`.

## Specs and requirements

003-R09 (grid arithmetic); spec 005 reuse (planned).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `Raster` conversions diverge from `GridView` | `test_grid_conventions.py` in `vacuum_mapping` fails | fix both together |
| Large inflation radius | cost grows with the square of the radius in cells (loop over offsets) | use small radii |
