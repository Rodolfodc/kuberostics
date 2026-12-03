# vacuum_detection/launch

## What it does

`detection.launch.py` starts the robot-side perception chain, local only or with the cloud.

## Layout

| File | Role | Kind |
|---|---|---|
| `detection.launch.py` | starts `detector_local`, `detection_selector`, `image_throttle` (offload only), `projector` (optional), plus `lifecycle_manager_optional` | launch |

| Argument | Default | Meaning |
|---|---|---|
| `offload` | `false` | `true` adds `image_throttle`; the cloud detector (K3s) is not started here |
| `local_weights`, `backend`, `device` | `yolo11n.pt`, `ultralytics`, `cpu` | local detector |
| `with_manager` | `true` | own `lifecycle_manager_optional`; false for a launch that already has one |
| `autostart` | `false` | with `with_manager:=false`, configure and activate each node through launch lifecycle events |
| `with_projector` | `false` | add the projector (needs TF and the map) |

## How it works

- The selector runs in both modes (only it publishes `/myRobot/perception/detections`); `detector_local` always publishes `.../detections/local`.
- Autostart goes one after the other (detector_local, detection_selector, image_throttle); the projector has its own independent chain so a perception failure does not cascade (Art. VII, D-09).

## Tests

| File | Covers | Requirements |
|---|---|---|
| `test/test_detection_launch.py` | structure for both `offload` values | 009a-R01, R03 |
| `test/test_launch_offload_false.py`, `test_launch_offload_true.py` | live graph with `backend:=null` | 009a-R01 |
| `test/test_launch_autostart.py` | all nodes reach `active` from launch events | 009a-R01 |

## Specs and requirements

009a-R01, R03, R11, R12, R13; D-09, D-26.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `autostart:=true` with the manager | ignored with a warning | set `with_manager:=false` |
| With the skeleton sequencer | names must be in `lifecycle_optional.yaml` | `with_manager:=false` |
