#!/usr/bin/env bash
# Starts the long-lived jazzy container "slamval-jazzy" (host network, domain 77 by default (SLAM_VAL_DOMAIN overrides), localhost discovery) with every src/vacuum_*
# package of the worktree given as $1 built (read-only mount; copied inside). Local-only helper (Art. V) for the SLAM validation.
# Usage: slam_val_up.sh WORKTREE
set -euo pipefail
WT="$(cd "$1" && pwd)"; B="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
docker rm -f slamval-jazzy >/dev/null 2>&1 || true
docker run -d --name slamval-jazzy --network host --cpus=4 -e ROS_DOMAIN_ID=${SLAM_VAL_DOMAIN:-77} -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v "$WT":/repo:ro -v "$B":/bench:ro -v "$HOME/vacuum_maps_val":/out osrf/ros:jazzy-desktop-full sleep infinity >/dev/null
docker exec slamval-jazzy bash -c '
set -e
mkdir -p /ws/src /maps && cd /ws
for p in /repo/src/vacuum_*; do cp -r "$p" src/; done
apt-get update -qq
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init >/dev/null
rosdep update --rosdistro jazzy >/dev/null
rosdep install --from-paths src --ignore-src -r -y --skip-keys "teleop_twist_keyboard" >/tmp/rosdep.log 2>&1 || { tail -20 /tmp/rosdep.log; exit 3; }
apt-get install -y -qq python3-pip >/dev/null 2>&1 || true
pip install --break-system-packages -q coppeliasim-zmqremoteapi-client scipy pillow >/dev/null 2>&1 || true
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 >/tmp/build.log 2>&1 || { tail -30 /tmp/build.log; exit 4; }
echo BUILD_OK'
