# vacuum_grid/test

pytest suite of `GridView`. Pure numpy, no ROS, no fixtures folder.

## What it does

Checks the grid conventions that mapping and docking rely on.

## Layout

| File | Role | Main classes/functions | Pure or ROS |
|---|---|---|---|
| `test_grid_view.py` | cell centre, floor conversion, round trip, input validation, inflation | `test_003_R09_*` | pure |

## Tests

| File | Covers | Requirement IDs |
|---|---|---|
| `test_grid_view.py` | all of `GridView` | 003-R09 |

Run: `cd src/vacuum_grid && python3 -m pytest -q test`.

## Specs and requirements

003-R09.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Changing a convention | `vacuum_mapping` `test_grid_conventions.py` fails too | update both |
