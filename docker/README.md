# docker/

Container images used to test the ROS packages on both distros (Art. X) and to run the cloud detector. Sources are never baked
into the test images: they are mounted or copied at run time. Images of other components live next to their code (table below).

## Resources

| Path | Kind | Purpose | How it is used |
|---|---|---|---|
| `jazzy/Dockerfile` | image | `FROM osrf/ros:jazzy-desktop-full`, tooling only | `scripts/test-docker.sh jazzy` |
| `lyrical/Dockerfile` | image | `FROM ros:lyrical-ros-base`, tooling only | `scripts/test-docker.sh lyrical` |
| `detector/Dockerfile` | image | cloud detector, `ARG ROS_DISTRO`, about 5 GB | `scripts/build-detector-local.sh`; import with `k3d image import`; Pod in `deploy/k8s/detector.yaml.tpl` |
| `detector/entrypoint.sh` | script | sources ROS, the overlay and the venv | image ENTRYPOINT |
| `detector/run-cloud.sh` | script | starts `detector_cloud` and takes it through configure and activate | container command |
| `detector/liveness.sh` | script | Pod `livenessProbe`: the node is in the ROS graph | `deploy/k8s/detector.yaml.tpl` |
| `detector/requirements.txt` | data | Python packages of the detector image | image build |

## Subfolders

| Folder | What |
|---|---|
| `jazzy/`, `lyrical/` | one Dockerfile each |
| `detector/` | detector image and its three scripts |

## Images that live elsewhere

| Image | Recipe | Spec |
|---|---|---|
| `escape-rl:<hash>` (training and tests) | `rl/Dockerfile`, run by `rl/run.sh` | 008 |
| `vacuum-cloud-rl:local` (training and twin Jobs) | `rl/cloud.Dockerfile` | 009b |
| ingestion, trap generator, approval | `deploy/cloud/{ingestion,trap_generator,approval}/Dockerfile` | 009b |
| transport benchmark | `deploy/transport-bench/Dockerfile` | 009a (Q-06) |

## Related

Specs 001 (test images) and 009a (detector). [scripts](../scripts/README.md), [infra](../infra/README.md), [deploy](../deploy/README.md).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Building the detector on GitHub Actions | free plan cannot hold a 5 GB image | build locally only |
| Detector image needs YOLO weights | not in the image (PVC `detector-weights`) | see `infra/README.md` |
| Which ROS distro | one per run, no mixed graphs | build one image per distro |

Not verified here: no image was built for this README.
