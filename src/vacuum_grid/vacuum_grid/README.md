# vacuum_grid (Python package)

The importable package of `src/vacuum_grid`: one module, `grid_view.py`.

## What it does

Gives other packages one definition of grid cell arithmetic and obstacle inflation. See the package-root README for users and conventions.

## Layout

| File | Role | Main classes/functions | Pure or ROS |
|---|---|---|---|
| `grid_view.py` | `GridView(cells, resolution, origin_x, origin_y)`: `height`, `width`, `in_bounds`, `cell_to_world`, `world_to_cell`, `inflated_obstacles`; constants `UNKNOWN`, `FREE`, `OCCUPIED` | `GridView` | pure |
| `__init__.py` | empty | | |

## How it works

`GridView` validates in the constructor (2-D array, positive resolution). `inflated_obstacles` shifts the obstacle mask over every offset inside the disk and ORs the results; radius 0 returns the obstacle cells themselves.

## Tests

`../test/test_grid_view.py` (003-R09).

## Specs and requirements

003-R09.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `world_to_cell` outside the map | returns indexes out of range | check `in_bounds` |
| Cell codes | must be -1, 0, 100 | threshold the `OccupancyGrid` first |
