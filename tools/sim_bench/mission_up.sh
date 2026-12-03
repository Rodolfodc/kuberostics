#!/usr/bin/env bash
# Local-only (Art. V). Starts the container "mission-jazzy" (image nav2dev:jazzy, see MISSION_SIM_VALIDATION.md for what it
# contains; host network, ROS domain 93 (env DOMAIN; above 232 DDS refuses to start), localhost discovery, 4 CPUs) and builds every src/vacuum_* package of this
# worktree plus the pinned IA368II packages (read-only mount). /out is the evidence folder (.sim/mission-run, gitignored, writable).
# Refuses to replace an existing container of that name.
# Usage: mission_up.sh [IA368II_PACKAGES_DIR]   (the folder holding myrobot_bringup and myrobot_interfaces; default: the pinned
#        checkout of the main repository, ../aspirador-ia368ii/src/deps/IA368II/myrobot_bringup_ws/src relative to the worktree)
set -euo pipefail
WT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PKGS="$(cd "${1:-$WT/../aspirador-ia368ii/src/deps/IA368II/myrobot_bringup_ws/src}" && pwd)"
mkdir -p "$WT/.sim/mission-run"
docker run -d --name mission-jazzy --network host --cpus=4 -e ROS_DOMAIN_ID="${DOMAIN:-93}" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  --entrypoint sleep -v "$WT":/repo:ro -v "$PKGS":/ia368ii:ro -v "$WT/.sim/mission-run":/out nav2dev:jazzy infinity >/dev/null
docker exec mission-jazzy bash -c '
set -e
mkdir -p /ws/src && cd /ws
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
echo "launch-testing-ros packages present after rosdep: $(dpkg -l | grep -c launch-testing-ros)"
echo BUILD_OK'
