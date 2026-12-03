# vacuum_contract_tests (inner Python package)

The pure contract logic and the rclpy glue used by the tests. See `../README.md` for how the tests are generated from `topics.yaml`.

## What it does

`contract.py` computes violations and returns them as strings; the tests decide what to do with them (toolbox style, D-18).
`graph.py` is the only file that knows about rclpy conventions.

## Layout

| File | Role | Main classes/functions | Pure or glue |
|---|---|---|---|
| `contract.py` | load `topics.yaml`; `Expectation` per entry (kind, name, type, QoS, owner(s), `frozen`, `since`, `max_publishers`, `sink`); `contract_problems` checks the YAML itself (duplicates, absolute names, three-part types, known QoS profile); `check_topic`, `check_named_type` compare with the graph | see above; `normalize_type` accepts `pkg/Name` as `pkg/msg/Name` | pure Python |
| `graph.py` | restrict discovery to localhost, random `ROS_DOMAIN_ID` in 190 to 219 (`DOMAIN_RANGE = (190, 220)`, upper bound exclusive), convert graph info to `Endpoint` | `isolate_environment`, `qos_of`, `endpoints` | ROS glue (no rclpy import at module level) |
| `__init__.py` | empty | | |

## How it works

`SIM_OWNERS` = `my_robot_scan_node`, `my_robot_vision_node`, `my_robot_odometry_node` (need CoppeliaSim). An
unknown QoS profile name in the contract raises `KeyError` (a contract bug). `find_contract` honours
`VACUUM_TOPICS_YAML`, else walks up from the file.

## Tests

`../test/test_contract_core.py` covers this package with no ROS. See `../test/README.md`.

## Specs and requirements

001-R03, R04, R12; D-18, Art. I.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Contract entry with `since` other than 001 | not checked here | extend `applies` only with a spec change |
| Domain range 190 to 219 | reserved for this package | do not reuse in other packages |
