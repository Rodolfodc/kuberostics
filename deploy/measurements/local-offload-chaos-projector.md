# Detector kill test with the projector chain, Lyrical, local k3d (009a-R15, R16, R12, R13)

Measured 2026-11-29, same setup as `local-offload-chaos-lyrical.md` (Lyrical on both sides, yolo11n in the cloud Pod and on the
robot, bridge as Zenoh client, loopback-only DDS, mode stand-in publisher) plus the **projector**. 5 kills, one run: an observation.

## Differences from the run without projector

- Source of `src/vacuum_detection`: `origin/fix/detection-lifecycle` @ `cc5fd327` (PR #68: projector activate fix, autostart).
  `tools/chaos/local_robot.sh start --distro lyrical --with-projector` now uses the launch arguments
  `with_projector:=true autostart:=true` (the launch configures and activates `detector_local`, `detection_selector`,
  `image_throttle`, `projector`) and waits until all four report `active`. The projector reached `active` in every start (it hung
  before the fix).
- The Pod has the new `readinessProbe` (marker `/tmp/detector_active` after configure and activate); "Ready" below means that.
- `tools/chaos/synthetic_camera.py` map: cell value 1 (one room). With the earlier all-0 map the projector dropped every
  detection as outside a mapped room (`dropped_area` 604 of 604, 0 markers), because `GridArea` counts only cells > 0 as mapped.
  The run is therefore not vacuous: the final telemetry reads projected 2548, accepted 4, dropped_tf 0, detections 4.
- `/detections_markers` is recorded in the bag.

## Result (`report.md`, `bag-info.txt`; raw files stay in the gitignored `tools/chaos/local-logs/`)

| kill | to OPEN (s) | within R15 bound 2.0 s | to CLOSED (s) | CLOSED after Pod ready (s) | mode changed | forwarded | dropped inactive | dropped stale |
|---|---|---|---|---|---|---|---|---|
| 1 | 1.00 | yes | 34.50 | 2.92 | no | 68 | 7 | 0 |
| 2 | 1.41 | yes | 34.98 | 3.98 | no | 68 | 7 | 0 |
| 3 | 1.56 | yes | 34.88 | 3.91 | no | 68 | 8 | 0 |
| 4 | 1.41 | yes | 34.90 | 3.87 | no | 68 | 7 | 0 |
| 5 | 1.37 | yes | 34.93 | 2.99 | no | 68 | 7 | 0 |

- R15: all within 2.0 s (1.00 to 1.56 s), mode unchanged in every window (stand-in publisher, see the other note). R16: 0 stamp
  violations in 534 detections. Pod restart (kill to rollout complete): 31.0 to 31.9 s.
- Bag over 360 s: 180 messages on `/detections_markers`, i.e. one MarkerArray every 2 s without a gap (the projector republishes
  its merged detections every `republish_period_s` = 2 s, R13), also across the outages; `dropped_tf` 0.
- Cost of the projector on the same 2 CPUs: no change in time to OPEN compared with the run without it.
- Not measured: markers per kill window individually, the projector with real depth or a moving robot, a camera other than the
  one still image, the consumer (2025S2 semantic node), impaired links, a remote cluster.
