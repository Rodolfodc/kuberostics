# vacuum_sim_bridge/test

## What it does

pytest suite of the bridges. Everything runs against `fakes.FakeSim` (no ZMQ, no CoppeliaSim) except `test_sim_live.py`.

## Layout

| File | What it covers | Requirement IDs | Kind |
|---|---|---|---|
| `conftest.py` | isolates rclpy tests: localhost discovery, a domain ID per test in 6-9 | Art. X | support |
| `fakes.py` | `FakeSim`, a fake `SimClient` | | support |
| `test_wheel_core.py` | Twist to wheel mapping, caps, timeout | 001-R23, 011-R03, D-03, D-06 | pure |
| `test_odometry_core.py` | both odometry sources | 001-R23, 011-R04, Q-03 | pure |
| `test_scan_core.py`, `test_camera_core.py` | scan and image conversion | 001-R23, D-07 | pure |
| `test_profile.py` | shipped YAML equals documented defaults | 001-R23 | pure |
| `test_robot_profile.py` | profile loader, validator, shipped profiles | 011-R02, R05, R07, R10 | pure |
| `test_dock_profile.py` | `dock.*` keys, validation, derived map numbers | 012-R25, R40, R42, R62, D-37 | pure |
| `test_beacon_core.py` | scene signals to strength and angle, hold | 012-R34, R35, D-41 | pure |
| `test_sim_client.py` | atomic wheel write degrades only on API errors | 001-R23, D-06 | pure (fake) |
| `test_nodes.py` | the four nodes against `FakeSim` | 001-R23, D-06, D-07 | ROS |
| `test_charging_base_node.py` | continuous beacon, 0.0 outside beam | 012-R34, D-41 | ROS |
| `test_launch.py` | launch replaces stock bridges by name | 001-R23, D-06 | ROS |
| `test_sim_live.py` | `ZmqSimClient` against a running simulator, marker `sim` | 001-R23 | local only |

Run: `scripts/test-docker.sh [jazzy|lyrical]`. Live: `VACUUM_SIM_LIVE=1 python3 -m pytest -m sim test/test_sim_live.py` (simulator running; ask the sim-operator).

## Specs and requirements

001-R23, spec 011, spec 012.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `test_sim_live.py` without the env var | skipped | set `VACUUM_SIM_LIVE=1` locally |
| Domain IDs 6-9 | reserved for this package by `conftest.py` | do not reuse in other packages |
