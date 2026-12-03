#!/usr/bin/env bash
# Local-only helper: runs a command in the container mission-jazzy with the ROS environment (domain 93) sourced.
# Usage: mission_dx.sh [-d] COMMAND...   (-d detaches)
D=""; [ "${1:-}" = "-d" ] && { D="-d"; shift; }
exec docker exec $D -e ROS_DOMAIN_ID=93 mission-jazzy bash -c 'source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash; exec "$@"' _ "$@"
