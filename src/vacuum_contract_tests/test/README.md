# test (vacuum_contract_tests)

## What it does

Three layers: pure tests of the contract logic and of `topics.yaml` itself, an opt-in live check against a graph you started, and a launch_testing check that starts the real skeleton.

## Layout

| File | Role |
|---|---|
| `conftest.py` | registers the `live` marker; calls `isolate_environment()` (localhost discovery, random domain 190 to 219, `DOMAIN_RANGE = (190, 220)` with the upper bound exclusive) unless `VACUUM_CONTRACT_LIVE=1` |

## Tests

| File | What it covers | Requirements |
|---|---|---|
| `test_contract_core.py` | contract well formed, scope by `since`, `/myRobot/cmd_vel` is `Twist` with one publisher, sink and docking entries, exclusion of owners, wrong QoS, wrong or extra publishers, stamped Twist fails, sink with subscriber fails, list owners; no ROS | 001-R03, R04, R12; 012-R21; D-13, D-18 |
| `test_live_graph.py` | one parametrized test per topic, service and action of `topics.yaml` against YOUR running graph; plus a literal check that `twist_mux` is the only publisher of `/myRobot/cmd_vel`; skipped unless `VACUUM_CONTRACT_LIVE=1` | 001-R03, R04, R12 |
| `test_live_launch.py` | `launch_testing`: launches `skeleton.launch.py` with `with_ia368ii:=false with_wheel_bridge:=false with_teleop:=false`, waits (conditions only) for the nodes and `lifecycle_manager_core` `is_active`, then runs the same checks with absent owners excluded; also checks the supervisor subscribes to the mode topic | 001-R03, R04 |

Run the live one: start `ros2 launch vacuum_bringup skeleton.launch.py with_teleop:=false`, then
`VACUUM_CONTRACT_LIVE=1 python3 -m pytest src/vacuum_contract_tests/test/test_live_graph.py` (from its docstring).
Whole package: `scripts/test-docker.sh <jazzy|lyrical>`.

## Specs and requirements

001-R03, R04, R12 (spec 001, tasks T022 and T023).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `VACUUM_CONTRACT_LIVE=1` without a graph | tests fail on purpose | start the launch first |
| `test_live_graph.py` needs the IA368II nodes (`test_live_launch.py` does not: it excludes absent owners and starts the skeleton itself with `with_ia368ii:=false`) | topics of absent owners reported missing | start your graph with the default `with_ia368ii:=true`; add only `with_teleop:=false` (teleop needs a terminal) |
| Contract entries of absent owners in `test_live_launch.py` | open (T023) | covered only with IA368II and the simulator |
