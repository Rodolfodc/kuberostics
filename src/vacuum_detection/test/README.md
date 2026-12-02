# vacuum_detection/test

## What it does

pytest suite: pure cores with a simulated clock, in-process node smoke tests, real-process lifecycle tests and live-graph launch tests (no simulator, no weights: `backend:=null`).

## Layout

| File | What it covers | Requirement IDs | Kind |
|---|---|---|---|
| `test_selector_core.py` | breaker table, age and watermark filters | 009a-R05 to R10 | pure |
| `test_throttle_core.py` | rate limit by stamp | 009a-R03, R11 | pure |
| `test_image_codec.py`, `test_image_decode.py` | JPEG encode; raw/compressed decode (RGB order) | 009a-R03 | pure (numpy, OpenCV) |
| `test_detector_core.py` | fake model, empty array vs failure, telemetry | 009a-R02 | pure |
| `test_projector_core.py` | synthetic TF buffer, drop without TF | 009a-R12, R13 | pure |
| `test_projector_markers.py` | set, filter, markers, pipeline, caches; consumer replica | 009a-R12, R13 | pure |
| `test_detection_selector_node.py`, `test_image_throttle_node.py`, `test_detector_node.py`, `test_projector_node.py` | node glue smoke tests, in-process | 009a-R12, R23 (projector) | ROS |
| `test_lifecycle_process.py` | nodes as real processes, lifecycle over services (catches executor deadlocks of `main()`) | 009a-R12 | ROS |
| `test_detection_launch.py` | launch structure | 009a-R01, R03 | ROS |
| `test_launch_offload_false.py`, `test_launch_offload_true.py`, `test_launch_autostart.py` | live graph | 009a-R01 | ROS |
| `launch_support.py`, `live_checks.py`, `conftest.py` | support: real launch with `backend:=null` on a private domain; shared checks; per-test domain | | support |

Run: `scripts/test-docker.sh [jazzy|lyrical]`. Pure cores: `python3 -m pytest test/test_selector_core.py` from `src/vacuum_detection`.

## Specs and requirements

Spec 009a.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Node tests without rclpy, numpy or OpenCV | skipped | run in the containers |
| Several rclpy inits in one process and domain | participant problems (flaky on both distros per `conftest.py`) | `conftest.py` uses a new domain per test; launch tests pick their own |
