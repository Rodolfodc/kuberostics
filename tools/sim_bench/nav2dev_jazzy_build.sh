#!/usr/bin/env bash
# Local-only (Art. V). Builds the image nav2dev:jazzy used by mission_up.sh (the host mission bench): osrf/ros:jazzy-desktop-full
# plus the Nav2 stack and the other binary packages the skeleton launch needs when it runs with nav:=true, the opennav dock
# strategy and real nodes. One layer of about 690 MB. The ZMQ client of CoppeliaSim is pip-installed by mission_up.sh at container
# start, and the vacuum_* and IA368II packages are built there, so nothing of the repository is baked in.
# The image already existed on this machine before this script was written (it was reconstructed from the image history), so this
# recipe was NOT used to produce the image that the recorded runs used; running it with TAG=nav2dev:jazzy-rebuild and comparing
# `apt list --installed | grep ros-jazzy-nav` is the way to check it.
# Env: TAG (default nav2dev:jazzy; refuses to overwrite an existing tag unless FORCE=1), BASE (default osrf/ros:jazzy-desktop-full).
set -euo pipefail
TAG="${TAG:-nav2dev:jazzy}"
BASE="${BASE:-osrf/ros:jazzy-desktop-full}"
if docker image inspect "$TAG" >/dev/null 2>&1 && [ "${FORCE:-0}" != "1" ]; then
  echo "image $TAG exists; set FORCE=1 to replace it or TAG=<other> to build next to it" >&2
  exit 1
fi
NAME="nav2dev-build-$$"
trap 'docker rm -f "$NAME" >/dev/null 2>&1 || true' EXIT
docker run --name "$NAME" "$BASE" bash -c '
set -e
apt-get update -qq
apt-get install -y -qq \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-opennav-docking ros-jazzy-slam-toolbox \
  ros-jazzy-robot-localization ros-jazzy-twist-mux ros-jazzy-vision-msgs ros-jazzy-tf2-sensor-msgs
# removed in the existing image too (rosdep installs it back at mission_up.sh; the reason was not recorded, kept for parity)
apt-get remove -y -qq ros-jazzy-launch-testing-ros || true
rm -rf /var/lib/apt/lists/*'
docker commit "$NAME" "$TAG" >/dev/null
echo "built $TAG"
