# src/: ROS 2 workspace packages

All packages are `vacuum_*`, written for ROS 2 Jazzy and Lyrical (Art. X). Logic is pure Python with no ROS imports; the
nodes are thin glue (CLAUDE.md, D-18). The third-party IA368II checkout lands in a gitignored, read-only subfolder
(fetched by `scripts/setup.sh` from `deps.repos`); it is not documented here.

| Package | Role | Runs on | Governing spec |
|---|---|---|---|
| [`vacuum_interfaces`](vacuum_interfaces/README.md) | library: `.msg/.srv/.action` only (`Submode`, `StuckEvent`, `OffloadStatus`, `Room`, `Escape`, `CoverRoom`, `Explore`, ...) | robot, cloud Pod, tests | 000, 001 |
| [`vacuum_supervisor`](vacuum_supervisor/README.md) | node `supervisor` (LifecycleNode) over the pure `SubmodeMachine` | robot | 001, 005 |
| [`vacuum_safety`](vacuum_safety/README.md) | node `stop_guard` (zero `Twist` on `mux/stop` while the stop lock is on) | robot | 001 (D-22) |
| [`vacuum_stubs`](vacuum_stubs/README.md) | nodes `coverage_server`, `escape_server`, `stuck_detector` (stubs) | robot (default of the skeleton), tests | 001 |
| [`vacuum_coverage`](vacuum_coverage/README.md) | nodes `coverage_server`, `escape_server` (scripted, or learned policy with `strategy: policy`), `stuck_detector` (real); `coverage.launch.py`, `stuck_escape.launch.py` | robot | 005 |
| [`vacuum_dock`](vacuum_dock/README.md) | nodes `dock_pose_estimator`, `dock_monitor`, `dock_stub`, CLI `dock_strategy_check`; `dock.launch.py`; strategies `opennav`, `stub`, `ia368ii` | robot | 012 |
| [`vacuum_mapping`](vacuum_mapping/README.md) | nodes `room_segmenter`, `exploration_server`, CLI `map_diff`; `exploration.launch.py` | robot | 003 |
| [`vacuum_grid`](vacuum_grid/README.md) | library: `GridView` occupancy-grid toolbox | robot (used by mapping and coverage) | 003, 005 |
| [`vacuum_detection`](vacuum_detection/README.md) | nodes `detector`, `detection_selector`, `image_throttle`, `projector`; `detection.launch.py` | robot (selector, throttle, projector, local detector); cloud Pod (`detector_cloud`) | 009a |
| [`vacuum_cloud_sync`](vacuum_cloud_sync/README.md) | node `cloud_sync` (MQTT spool and upload, approved weights); `cloud_sync.launch.py` | robot (optional manager) | 009b |
| [`vacuum_sim_bridge`](vacuum_sim_bridge/README.md) | nodes `my_robot_{scan,vision,cmd_vel,odometry,charging_base}_node`; `sim_bridges.launch.py` | robot side, talks to CoppeliaSim on the host | 000 (D-14), 011 |
| [`vacuum_bringup`](vacuum_bringup/README.md) | launch and config: `skeleton.launch.py`, `nav.launch.py`, `map_tf.launch.py`, `twist_mux.yaml`; nodes `lifecycle_sequencer`, `dummy_lifecycle_node` | robot | 001, 005 |
| [`vacuum_contract_tests`](vacuum_contract_tests/README.md) | tests only: `contract.py` generated from `topics.yaml` plus live-graph checks | tests | 001 |

Not merged yet (open pull request, not in this tree): SLAM (#95). The escape policy wiring (#77) is on `main`: `escape_server` takes `strategy: policy` (default `scripted`).
`vacuum_stubs` and `vacuum_coverage` ship nodes with the same names (`coverage_server`, `escape_server`, `stuck_detector`); only one set is launched at a time. The stubs are the default of `skeleton.launch.py`; the real ones are opt-in through `real_coverage` and `real_nodes`.
Every package above has its own `README.md` (linked in the table); `docs/STATUS.md` says what is real and what is a stub.

| Related READMEs | Link |
|---|---|
| `vacuum_bringup` launches the other packages | [bringup](vacuum_bringup/README.md), [launch](vacuum_bringup/launch/README.md), [supervisor](vacuum_supervisor/README.md), [safety](vacuum_safety/README.md), [stubs](vacuum_stubs/README.md), [coverage](vacuum_coverage/README.md), [dock](vacuum_dock/README.md), [cloud_sync](vacuum_cloud_sync/README.md), [sim_bridge](vacuum_sim_bridge/README.md) |
| Stubs and real nodes share node names | [stubs](vacuum_stubs/README.md), [coverage](vacuum_coverage/README.md) |
| Messages used everywhere | [interfaces](vacuum_interfaces/README.md); checked by [contract_tests](vacuum_contract_tests/README.md) |
| Map toolbox | [grid](vacuum_grid/README.md), [mapping](vacuum_mapping/README.md), [coverage](vacuum_coverage/README.md) |

## README conventions

Every directory that contains Python files has a `README.md` (package root, inner Python package, sub-packages,
`launch/`, `test/`, `scripts/`); `vacuum_interfaces` has one at its root. Package roots also explain the non-Python
files next to the code (`config/`, `launch/`, `package.xml`, `resource/`). Use these headings, in this order, and
omit one only if it does not apply; English; under about 110 lines; name functions and classes, not line numbers.

1. `# <name>` and a one-sentence purpose.
2. `## What it does`: 3 to 6 lines, its place in the chain and what runs on the robot or only in tests.
3. `## Layout`: table `file | role | main classes/functions | pure Python or ROS glue`.
4. `## ROS interface` (package root only): tables of topics/services/actions and of parameters with defaults; point to
   `specs/000-system/contracts/topics.yaml` instead of copying it.
5. `## How it works`: states and transitions, timing, invariants, safety rules, why.
6. `## Tests`: file, what it covers, requirement IDs, how to run one test (only commands that exist), flaky tests.
7. `## Specs and requirements`: spec numbers and requirement IDs.
8. `## Gotchas`: table `situation | effect | what to do` (Jazzy vs Lyrical, unstamped Twist, stop lock).

Use tables for anything tabular. Describe only what exists on `main`; write "unclear from code" when unsure.

## Build and test

Docker only (commands from `scripts/test-docker.sh` and CLAUDE.md; not verified here):

```bash
scripts/test-docker.sh               # both distros
scripts/test-docker.sh lyrical       # one distro
```

Tests that need CoppeliaSim are skipped unless enabled (`VACUUM_SIM_LIVE=1`); the live-graph contract tests run with
`VACUUM_CONTRACT_LIVE=1`.
