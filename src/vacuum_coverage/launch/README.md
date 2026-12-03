# vacuum_coverage/launch

Launch files to run the coverage nodes alone (Art. III). Both are installed by `setup.py`.

## What it does

They start the real nodes as `LifecycleNode`s. With `autostart:=true` (default here) they configure and activate on their own; with `autostart:=false` they stay unconfigured for `lifecycle_manager_core`.

## Layout

| File | Role | Main functions | Pure or ROS |
|---|---|---|---|
| `coverage.launch.py` | `coverage_server` alone; args `autostart`, `robot_radius_m` (0.0 = keep node default), `sim_slowdown` (1.0) | `generate_launch_description`, `radius_override` | launch (uses pure `core.slowdown`) |
| `stuck_escape.launch.py` | `stuck_detector` and `escape_server` together; sets `outcome: auto`; arg `autostart`, `sim_slowdown` | `generate_launch_description`, `ScaledDefault` | launch |

## How it works

`sim_slowdown` multiplies the wall-clock timeouts using `core/slowdown.py`; the defaults come from the config classes, so nothing is duplicated. An invalid factor fails at launch.

## Tests

`test_coverage_launch.py`, `test_coverage_launch_radius.py`, `test_stuck_escape_launch.py` in `../test/`.

## Specs and requirements

005-R28, R33, R26; 011-R06 (`robot_radius_m`).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `sim_slowdown` default 1.0 | no parameter overridden | pass the same factor as `nav.launch.py` |
| `robot_radius_m` negative or non-finite | `ValueError` at launch | give a finite value >= 0 |
