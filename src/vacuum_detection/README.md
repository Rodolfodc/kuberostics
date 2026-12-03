# vacuum_detection

Robot side of spec 009a (detector offload): detector, circuit-breaker selector, image throttle and the projector that produces the markers for the 2025S2 semantic node.

## What it does

- Chain: `/camera` -> `detector_local` (YOLO, on the robot) and, with offload, `image_throttle` -> compressed RGB to a cloud detector (K3s, not started here) -> `detection_selector` -> `/myRobot/perception/detections` -> `projector` (+ `/camera_depth`, TF, `/topologic_map`) -> `/detections_markers`.
- `detection_selector` is the only publisher of `/myRobot/perception/detections` (`max_publishers: 1`); it forwards the cloud while healthy and the local stream otherwise. The local detector is always hot standby.
- The projector always runs on the robot; only compressed RGB ever leaves it. Perception is optional (Art. VII): the chain sits under `lifecycle_manager_optional`.
- Package rule (D-18 to D-20): decisions live in pure cores with injected clock and logger; nodes are thin `LifecycleNode`s.

## Layout

| Path | Role | Kind |
|---|---|---|
| `vacuum_detection/` | pure cores and nodes, see its README | pure + ROS glue |
| `launch/detection.launch.py` | the chain, see `launch/README.md` | launch |
| `test/` | pytest and live-graph launch tests, see its README | tests |
| `requirements-detector.txt` | optional `ultralytics` (+ torch) for `backend:=ultralytics`; not rosdep keys | build |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/` | ament_python package; console scripts `detection_selector`, `image_throttle`, `projector`, `detector` | build |

## ROS interface

Single source: `specs/000-system/contracts/topics.yaml` (topics and `parameters` section). All nodes are lifecycle nodes.

| Node | Name | Type | Direction | Purpose |
|---|---|---|---|---|
| `detector` (`detector_local`; `detector_cloud` in K3s) | `/camera` or `/myRobot/perception/rgb_throttled/compressed` | `Image` / `CompressedImage` | in | RGB input (`input_type`) |
| `detector` | `/myRobot/perception/detections/local` (cloud: `.../cloud`) | `vision_msgs/Detection2DArray` | out | detections, image header copied, empty array when nothing found |
| `detector` | `/myRobot/telemetry/<node name>` | `DiagnosticArray` | out | inference time |
| `image_throttle` | `/camera` | `Image` | in | RGB |
| `image_throttle` | `/myRobot/perception/rgb_throttled/compressed` | `CompressedImage` (JPEG) | out | to the cloud, header copied |
| `detection_selector` | `.../detections/cloud`, `.../detections/local` | `Detection2DArray` | in | the two sources |
| `detection_selector` | `/myRobot/perception/detections` | `Detection2DArray` | out | forwarded detections |
| `detection_selector` | `/myRobot/perception/offload_status` | `vacuum_interfaces/OffloadStatus` | out | state and counters, 1 Hz |
| `detection_selector` | `/myRobot/notifications` | `vacuum_interfaces/Notification` | out | `CLOUD_DETECTOR_DOWN`, `CLOUD_DETECTOR_RECOVERED` |
| `projector` | `/myRobot/perception/detections`, `/camera_depth`, `/topologic_map` | `Detection2DArray`, `Image`, `OccupancyGrid` | in | detections, depth (32FC1 m or 16UC1 mm), map |
| `projector` | `/detections_markers` | `visualization_msgs/MarkerArray` | out | CUBE + TEXT_VIEW_FACING in `map` |
| selector, throttle, projector | `/myRobot/telemetry/detection_selector`, `.../image_throttle`, `.../projector` | `DiagnosticArray` | out | metrics |

| Node | Parameter | Default | Meaning |
|---|---|---|---|
| `detection_selector` | `max_age_s` | 0.67 | age limit of a response |
| | `open_threshold_s` | 1.5 | cloud silence that opens the breaker |
| | `close_threshold_s` | 0.5 | max age of a cloud response to start recovery |
| | `stable_window_s` | 3.0 | stability needed to close again |
| | `status_rate_hz`, `tick_rate_hz` | 1.0, 10.0 | status period; silence check rate |
| | `cloud_topic`, `local_topic`, `output_topic` | see table above | topics. Invariant `close < max_age <= open` checked on configure |
| `image_throttle` | `image_rate_hz` | 2.0 (> 0) | send rate |
| | `jpeg_quality`, `telemetry_rate_hz` | 80, 1.0 | encoding, telemetry |
| | `input_topic`, `output_topic` | `/camera`, rgb_throttled compressed | topics |
| `detector` | `backend` | `ultralytics` (or `null`) | model backend |
| | `weights` | `yolo11n.pt` local, `yolo11x.pt` cluster | weights or path |
| | `device`, `score_threshold`, `iou_threshold`, `image_size`, `max_detections` | `cpu`, 0.25, 0.45, 640, 100 | inference settings |
| | `input_type`, `input_topic`, `output_topic`, `telemetry_rate_hz` | `image`, ... | `image` or `compressed` |
| `projector` | `detections_topic`, `depth_topic`, `map_topic`, `output_topic` | `/myRobot/perception/detections`, `/camera_depth`, `/topologic_map`, `/detections_markers` | topics |
| | `target_frame`, `camera_frame` | `map`, empty (detection header) | frames |
| | `fx fy cx cy` | 589.4, 589.4, 319.5, 239.5 | intrinsics (`camera_fx` of the model profile) |
| | `tf_timeout_s`, `republish_period_s` | 0.1, 2.0 | TF wait; republish of the whole set |
| | `min_confidence`, `allowed_labels`, `check_mapped_area`, `merge_distance_m` | 0.7, unset (all), true, 0.5 | filters and merge |
| | `depth_cache_size`, `depth_cache_max_age_s`, `depth_tolerance_s`, `depth_window_px`, `telemetry_rate_hz` | 8, 2.0, 0.05, 2, 1.0 | depth lookup, telemetry |

## How it works

Circuit breaker of `SelectorCore` (each response ends in exactly one counter):

| From | Event | To |
|---|---|---|
| CLOSED | no healthy cloud response (age <= `max_age_s`) for `open_threshold_s` (tick) | OPEN, notify `CLOUD_DETECTOR_DOWN` |
| OPEN | cloud response with age <= `close_threshold_s` | HALF_OPEN |
| HALF_OPEN | cloud response with age > `close_threshold_s`, or cloud silent `open_threshold_s` | OPEN |
| HALF_OPEN | stable for `stable_window_s` | CLOSED, notify `CLOUD_DETECTOR_RECOVERED` |

- Per response order: health and transitions (cloud only), source gate (CLOSED wants cloud, else local: `dropped_inactive`, R07), age (`dropped_stale`, R05), watermark (stamp must increase: `dropped_watermark`, R06). A timer calls `tick()` at `tick_rate_hz` so silence opens the breaker without any response. `restart_grace` runs on activation.
- With `offload:=false` there is no cloud input: the breaker opens after 1.5 s and forwards local; until then local counts as `dropped_inactive`, and `CLOUD_DETECTOR_DOWN` is sent once.
- The throttle limits by photo stamp (R03) and knows nothing about the breaker, so the probe keeps its rate while OPEN (R11).
- The projector owns the persistent `DetectionSet` and republishes all of it every `republish_period_s` because the 2025S2 semantic node drops what arrives before `/topologic_map` and keeps no history; it never sends DELETE and rejects NaN poses. The consumer reads the TEXT marker (`ns=detections_text`, `id=det_id+100000`, `"<label> (<det_id>)"`); the CUBE is for RViz. TF is queried at the detection `header.stamp`; depth is the cache entry nearest to that stamp within `depth_tolerance_s`. Without a map, `check_mapped_area` drops detections. Telemetry counters: `projected`, `dropped_tf/depth/label/confidence/nan/area`, `accepted`, `merged`, `detections`.
- To add a projector filter: add a `check_*` method to `DetectionFilter` returning `None` or a reason (counter `dropped_<reason>`), call it in `ProjectionPipeline.process`, add the parameter to the node and to `topics.yaml` in the same commit, add a `test_009a_R13_...` test.
- To add a detector: any node that publishes `Detection2DArray` with the image header on `.../detections/local` or `/cloud`, or point `local_topic`/`cloud_topic` at it.

## Tests

See `test/README.md`. Both distros: `scripts/test-docker.sh [jazzy|lyrical]`. Pure cores without ROS: `cd src/vacuum_detection && python3 -m pytest test/test_selector_core.py test/test_projector_core.py test/test_throttle_core.py`. Node tests need rclpy and skip without it.

## Specs and requirements

Spec 009a (`specs/009a-offload`): 009a-R01 to R14, R23; `markers-format.md`; D-09, D-16, D-18 to D-20, D-26.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `ultralytics`/torch missing | detector fails to configure with instructions (`DetectorDependencyError`) | install `requirements-detector.txt`, or `backend:=null` |
| Python 3.14 (Lyrical) | torch wheels not verified | run the detector from its container image if pip finds none |
| `with_manager:=true` with `autostart:=true` | `autostart` ignored with a warning | use `with_manager:=false` for launch-driven start |
| Skeleton sequencer | needs node names in `vacuum_bringup/config/lifecycle_optional.yaml` | use `with_manager:=false` and add them |
| Two publishers on `/myRobot/perception/detections` | breaks the contract | only the selector publishes it |
| Thresholds violating `close < max_age <= open` | selector fails to configure | fix parameters |
| Projector before the first `/topologic_map` | detections dropped | provide the map or `check_mapped_area:=false` |
