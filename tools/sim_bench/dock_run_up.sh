#!/usr/bin/env bash
# Local-only (Art. V). Starts the container "simdock-jazzy" (nav2dev:jazzy, which has Nav2 and opennav_docking; host
# network, ROS domain 87, localhost discovery, 6 CPUs) and builds the src/vacuum_* packages of this worktree plus the
# pinned IA368II packages (read-only mount). Refuses to replace an existing container of that name.
# Usage: dock_run_up.sh IA368II_PACKAGES_DIR   (the folder holding myrobot_bringup and myrobot_interfaces)
set -euo pipefail
WT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; PKGS="$(cd "$1" && pwd)"
docker run -d --name simdock-jazzy --network host --cpus=6 -e ROS_DOMAIN_ID=87 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  --entrypoint sleep -v "$WT":/repo:ro -v "$PKGS":/ia368ii:ro nav2dev:jazzy infinity >/dev/null
docker exec simdock-jazzy bash -c '
set -e
mkdir -p /ws/src /ws/log_run && cd /ws
cp -r /repo/src/vacuum_* src/
cp -r /ia368ii/myrobot_bringup /ia368ii/myrobot_interfaces src/
source /opt/ros/jazzy/setup.bash
apt-get update -qq
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init >/dev/null
rosdep update --rosdistro jazzy >/dev/null
rosdep install --from-paths src --ignore-src -r -y >/tmp/rosdep.log 2>&1 || { tail -20 /tmp/rosdep.log; exit 3; }
apt-get install -y -qq python3-pip >/dev/null
pip install --break-system-packages -q coppeliasim-zmqremoteapi-client
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 >/tmp/build.log 2>&1 || { tail -30 /tmp/build.log; exit 4; }
echo BUILD_OK'
