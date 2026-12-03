#!/usr/bin/env bash
# Local-only helper: runs a command in the mission container (env MISSION_CONTAINER, default mission-jazzy; ROS domain env DOMAIN,
# default 93) with the ROS environment sourced.
# Usage: mission_dx.sh [-d] COMMAND...   (-d detaches)
D=""; [ "${1:-}" = "-d" ] && { D="-d"; shift; }
exec docker exec $D -e ROS_DOMAIN_ID="${DOMAIN:-93}" "${MISSION_CONTAINER:-mission-jazzy}" bash -c 'source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash; exec "$@"' _ "$@"
