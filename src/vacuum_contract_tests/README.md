# vacuum_contract_tests

Tests that check the running ROS graph against `specs/000-system/contracts/topics.yaml`. The package ships no node, only a pure helper library and tests.

## What it does

`topics.yaml` is the single source of truth for topic, service and action names, types, QoS profiles, owners,
`max_publishers` and `sink` topics. The tests are not written per topic: `contract.py` reads the YAML,
`build_expectations` turns every in-scope entry into an `Expectation`, and the tests are parametrized over that list.
A new contract entry is therefore checked without touching a test. The graph is read with rclpy, converted to
`Endpoint` objects by `graph.py`, and compared by pure functions. Tests need a ROS graph (no simulator, except
the opt-in sensor topics); they run in CI as part of `colcon test`.

## Layout

| Path | Role | Main classes/functions | Pure or glue |
|---|---|---|---|
| `vacuum_contract_tests/contract.py` | read contract, build expectations, compare with endpoints | `load_contract`, `find_contract`, `build_expectations`, `applies`, `check_topic`, `check_named_type`, `contract_problems`, `Expectation`, `Endpoint`, `QosSpec`, `SIM_OWNERS` | pure Python, no ROS imports |
| `vacuum_contract_tests/graph.py` | rclpy glue: graph info to `Endpoint`, isolation of the test graph | `isolate_environment`, `endpoints`, `qos_of`, `DOMAIN_RANGE` | ROS glue |
| `test/` | see `test/README.md` | | |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/vacuum_contract_tests` | ament_python metadata and index marker; runtime deps `python3-yaml`, `rclpy` | | build files |

## How it works

Scope (`applies`): an entry is checked when its `since` is `"001"` or absent; later specs (for example
`/detections_markers`, since 009a) are out of scope even when frozen. `check_topic` verifies, in this order:
existence (publisher or subscriber), type of every endpoint, QoS of every publisher, `max_publishers` (001-R03),
owner restriction for `max_publishers: 1` and sink topics, and sinks (no subscriber, owner publishes: D-04, 001-R12).
Owner may be a list (alternatives such as `slam_toolbox` or `map_server`). Services and actions: existence and type.
Entries whose owner is only in `exclude_owners` are dropped.

| Environment variable | Where | Effect |
|---|---|---|
| `VACUUM_CONTRACT_LIVE=1` | `test_live_graph.py`, `conftest.py` | enables the live tests against a graph you started (`ros2 launch vacuum_bringup skeleton.launch.py with_teleop:=false`); without it they are skipped with a reason; with it and no graph they fail. It also stops `conftest.py` from isolating the domain, so your graph is used |
| `VACUUM_CONTRACT_WITH_SIM=1` | `test_live_graph.py` | also expects the CoppeliaSim sensor topics (owners in `SIM_OWNERS`); excluded by default (Art. V) |
| `VACUUM_CONTRACT_SETTLE_S` | `test_live_graph.py` | DDS discovery wait, default 4 s |
| `VACUUM_TOPICS_YAML` | `find_contract` | path to another contract file (default: walk up to `specs/000-system/contracts/topics.yaml`) |

## Tests

See `test/README.md`. Repeat the live tests: `REPEAT_ENV=VACUUM_CONTRACT_LIVE=1 scripts/repeat-test-docker.sh jazzy vacuum_contract_tests test_live 5` (from the script header).

## Specs and requirements

001-R03 (one `twist_mux` publisher on `/myRobot/cmd_vel`), 001-R04 (existence, type, QoS), 001-R12 (sink and docking remaps); Art. I, Art. V; D-18.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Jazzy rmw reports QoS depth 0 for endpoints it does not own | false QoS mismatch | `qos_of` takes the contract depth for 0; reliability and durability are always compared |
| `package.xml` has no `test_depend` on `vacuum_bringup` | it would close a dependency cycle that colcon refuses to order | the live tests read the bringup share directory at run time; the workspace must be installed |
| Interfaces of absent owners (`behaviour_server`, `myrobot`, dock owners, sensor bridges) | would be reported missing | `test_live_launch.py` excludes them (`ABSENT_OWNERS`); only the opt-in `test_live_graph.py` needs the IA368II nodes (start `skeleton.launch.py` with its default `with_ia368ii:=true`, plus `with_teleop:=false` because teleop needs a terminal) |
| Module-level `pytest.skip` | aborts collection of siblings under the ROS launch_testing plugin (seen on Lyrical) | skips are per-test markers |
