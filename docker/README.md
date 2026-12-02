# docker/: container images

| Folder | What |
|---|---|
| `jazzy/Dockerfile` | `FROM osrf/ros:jazzy-desktop-full`; used by `scripts/test-docker.sh` |
| `lyrical/Dockerfile` | `FROM ros:lyrical-ros-base`; same, for Lyrical |
| `detector/` | cloud detector image (`ARG ROS_DISTRO`): `Dockerfile`, `entrypoint.sh`, `liveness.sh` (Pod probe), `run-cloud.sh` (starts `ros2 run vacuum_detection detector` as `detector_cloud`), `requirements.txt` |

Specs: 001 (test images), 009a (detector). The detector image is about 5 GB and is built locally only
(`scripts/build-detector-local.sh`, see `infra/README.md`), never on GitHub Actions. Other images live next to their code:
`rl/Dockerfile`, `rl/cloud.Dockerfile` (specs 008, 009b) and `deploy/cloud/*/Dockerfile`. Not verified here: no image was
built for this file.
