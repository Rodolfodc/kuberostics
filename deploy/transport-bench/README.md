# deploy/transport-bench/

Benchmark of the robot-to-cluster transport, `rmw_zenoh` against `zenoh-bridge-ros2dds` (Q-06, 009a-R03). A 80 KB JPEG is
published at 2 Hz, echoed by the cloud side, and the round trip is read from the echoed header stamp. Q-06 is decided in favour of the
bridge; the numbers are in `deploy/measurements/robot-cloud-transport-benchmark.md`.

## Resources

| File | Kind | Purpose |
|---|---|---|
| `Dockerfile` | image | ROS 2, `rmw_zenoh`, CycloneDDS and the bench node; `ARG ROS_DISTRO` (default `lyrical`) |
| `entrypoint.sh` | script | `entrypoint.sh <rmw\|dds> <echo\|pub> [bench.py args...]` |
| `bench.py` | node | `pub` (robot: publishes and measures) and `echo` (cloud: returns the detections message) roles |
| `bridge-robot.json5` | config | robot-side bridge allow-list for the test (RGB out, detections in) |
| `k8s/transport-bench.yaml` | manifest | namespace `transport-bench`, ConfigMap, Deployments (start at 0 replicas, one scaled up at a time), Service |

Run: `scripts/transport-bench.sh [--duration S] [--distro lyrical] [--scenarios "lan wan"] [--transports "rmw bridge"]`
(needs the local cluster; statistics by `scripts/transport_bench_stats.py`). Not run here.

## Related

[`scripts/README.md`](../../scripts/README.md), [`../measurements`](../measurements/README.md), [`../bridge`](../bridge/README.md), spec `009a-offload`.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Image `transport-bench:<distro>` | never pulled | build and `k3d image import` (the script does the cluster side with `imagePullPolicy: Never`) |
| Measured on Lyrical only | Jazzy not measured | do not quote the numbers for Jazzy |
