# vacuum_detection (Python package)

Pure cores and thin lifecycle nodes of the perception chain (spec 009a).

## What it does

Four executables (`detector`, `image_throttle`, `detection_selector`, `projector`) delegate every decision to a pure class; the pure classes run in pytest with a simulated clock. Only `yolo_model.py` touches the optional `ultralytics`/torch, imported lazily.

## Layout

| File | Role | Main classes/functions | Kind |
|---|---|---|---|
| `selector_core.py` | circuit breaker, source gate, age and watermark filters | `SelectorCore`, `CLOSED/OPEN/HALF_OPEN` | pure |
| `detection_selector_node.py` | wires two inputs to the core; status, notifications, telemetry | `DetectionSelectorNode` | ROS glue |
| `throttle_core.py` | rate limit by photo stamp | `ThrottleCore` | pure |
| `image_codec.py` | raw/compressed decode, JPEG encode (numpy + OpenCV, no `cv_bridge`) | `encode_jpeg`, `decode_raw`, `decode_compressed`, `check_quality` | pure |
| `image_throttle_node.py` | RGB in, JPEG out at `image_rate_hz` | `ImageThrottleNode` | ROS glue |
| `detector_core.py` | runs an injected model, score filter, count bound, timing; `None` = failed inference, `[]` = nothing seen | `DetectorCore`, `DetectorModel`, `NullModel`, `Detection` | pure |
| `yolo_model.py` | Ultralytics adapter | `YoloModel`, `load_yolo`, `DetectorDependencyError` | adapter |
| `detector_node.py` | image in, `Detection2DArray` out | `DetectorNode` | ROS glue |
| `projection_core.py` | pixel + depth + TF at photo stamp to a 3D point | `ProjectorCore`, `pixel_to_camera`, `Transform` | pure |
| `detection_filter.py` | confidence, labels, NaN, mapped area | `DetectionFilter`, `GridArea`, `normalize_label` | pure |
| `detection_set.py` | persistent detections, same-label merge within `merge_distance_m` | `DetectionSet`, `Detection` | pure |
| `marker_spec.py` | set to plain marker dataclasses | `build_markers`, `MarkerSpec` | pure |
| `projector_pipeline.py` | filter, project, filter, add; counters | `ProjectionPipeline` | pure |
| `stamp_cache.py`, `depth_sampling.py` | depth by stamp (size and age bound); median depth around a pixel | `StampCache`, `depth_at` | pure |
| `projector_node.py` | parameters, tf2 buffer, depth cache, `Marker` conversion, telemetry | `ProjectorNode` | ROS glue |
| `ros_common.py` | QoS profiles, `stamp_to_sec`, `node_now_sec`, `build_diagnostics`; no decisions | | ROS helper |

## How it works

- Cores get clock, notify callback and logger injected; time is robot-clock seconds, a response is described by source and photo `stamp`.
- Ages are `now - header.stamp`; the headers of the images are copied through detector and projector (timestamp echo).
- Details of the breaker and the projector: package README.

## Tests

Covered by `../test/` (see its README).

## Specs and requirements

009a-R01 to R14, R23.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| New policy (labels, area) | belongs in the projector, not in the selector | the selector judges transport health only |
| Detector inference fails | core returns `None`, nothing is published | not the same as `[]` (saw nothing) |
