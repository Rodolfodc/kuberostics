#!/usr/bin/env bash
# Local-only (Art. V). Live check of the course charging-base topics against the House scene copy with the dock added
# (dock_scene_setup.py add / unocclude / dock-robot done, simulator started with tools/sim.sh on port 23000, GUI on).
# Starts a throw-away container "dockprobe-jazzy" (jazzy, host network, ROS domain 79, localhost discovery) that runs: the course charging_base_node
# and battery_node (read-only mount of the course autodocking folder), our vacuum_sim_bridge my_robot_cmd_vel_node (the worktree, read-only),
# the topic printer and a Twist publisher; this host side teleports the robot in front of the dock and logs the pose.
# Needs the zmq client wheels unpacked in PYLIB (pure Python; pyzmq and cbor2 for cp312 manylinux), see the facts file.
# Usage: dock_scene_live_check.sh COURSE_AUTODOCKING_DIR PYLIB WALL_SECONDS LINEAR_X [drive_log options, e.g. --start-d 1.2]
set -euo pipefail
COURSE=$(cd "$1" && pwd); PYLIB=$(cd "$2" && pwd); SEC=$3; V=$4; shift 4
WT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd); mkdir -p "$WT/.sim/notes"
docker rm -f dockprobe-jazzy >/dev/null 2>&1 || true
docker run -d --name dockprobe-jazzy --network host -e ROS_DOMAIN_ID=79 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST --entrypoint sleep \
  -v "$WT":/repo:ro -v "$COURSE":/course:ro vacuum-ci:jazzy infinity >/dev/null
docker cp "$PYLIB" dockprobe-jazzy:/tmp/pylib
run() { docker exec -d dockprobe-jazzy bash -c "source /opt/ros/jazzy/setup.bash; export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=\$PYTHONPATH:/tmp/pylib:/repo/src/vacuum_sim_bridge; $1"; }
run 'python3 /course/charging_base_node.py > /tmp/cb.log 2>&1'
run 'python3 /course/battery_node.py > /tmp/batt.log 2>&1'
run 'python3 -c "from vacuum_sim_bridge.cmd_vel_node import main; main()" --ros-args -r /cmd_vel:=/myRobot/cmd_vel > /tmp/cmd_vel.log 2>&1'
sleep 5
run "python3 /repo/tools/sim_bench/dock_scene_topics_probe.py $SEC > /tmp/topics.log 2>&1"
run "ros2 topic pub -t $((SEC * 10)) -r 10 /myRobot/cmd_vel geometry_msgs/msg/Twist '{linear: {x: $V}}' > /tmp/pub.log 2>&1"
python3 "$WT/tools/sim_bench/dock_scene_drive_log.py" "$SEC" "$@" > "$WT/.sim/notes/live_pose.log"
sleep 3
docker cp dockprobe-jazzy:/tmp/topics.log "$WT/.sim/notes/live_topics.log"
docker rm -f dockprobe-jazzy >/dev/null
echo "logs: $WT/.sim/notes/live_pose.log and live_topics.log (stop the simulation afterwards: the robot returns to the docked start pose)"
