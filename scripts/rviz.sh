#!/usr/bin/env bash
# Start RViz2 in a throwaway container on the host network, showing the running robot (src/vacuum_bringup/rviz).
#
#   scripts/rviz.sh [-d DOMAIN_ID] [-i IMAGE] [-w WORKSPACE_INSTALL_DIR]
#
# DOMAIN_ID: -d, else $ROS_DOMAIN_ID, else 0. ROS_AUTOMATIC_DISCOVERY_RANGE is $ROS_AUTOMATIC_DISCOVERY_RANGE or
# LOCALHOST (the robot stack must use the same one). Image default osrf/ros:jazzy-desktop-full (ships rviz2).
# The vacuum_bringup config is taken from the repo checkout when no workspace overlay (-w, a colcon install dir
# containing setup.bash) is given. Needs a running X server and permission for the container to use it:
#   xhost +local:        (once per login; revert with: xhost -local:)
# The container is --rm and named only by the process id; this script stops nothing else.
set -euo pipefail
domain="${ROS_DOMAIN_ID:-0}"; image="osrf/ros:jazzy-desktop-full"; overlay=""
while getopts "d:i:w:h" opt; do
  case "$opt" in
    d) domain="$OPTARG" ;; i) image="$OPTARG" ;; w) overlay="$OPTARG" ;;
    *) sed -n 2,12p "$0"; exit 2 ;;
  esac
done
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${DISPLAY:?DISPLAY is not set (run from a graphical session)}"
distro="${image##*/}"; distro="${distro#*:}"; distro="${distro%%-*}"
mounts=(-v /tmp/.X11-unix:/tmp/.X11-unix -v "$repo/src/vacuum_bringup/rviz:/rviz:ro")
inner='source /opt/ros/'"$distro"'/setup.bash; cfg=/rviz/vacuum.rviz'
if [[ -n "$overlay" ]]; then
  overlay="$(cd "$overlay" && pwd)"
  mounts+=(-v "$overlay:$overlay:ro")   # same path inside: colcon setup files may hold absolute prefixes
  inner+="; source '$overlay/setup.bash'"'; cfg="$(ros2 pkg prefix vacuum_bringup)/share/vacuum_bringup/rviz/vacuum.rviz"'
fi
inner+='; exec ros2 run rviz2 rviz2 -d "$cfg" --ros-args -p use_sim_time:=true'
exec docker run --rm --name "vacuum-rviz-$$" --network host --ipc host \
  -e DISPLAY="$DISPLAY" -e ROS_DOMAIN_ID="$domain" \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}" \
  "${mounts[@]}" --entrypoint bash "$image" -c "$inner"
