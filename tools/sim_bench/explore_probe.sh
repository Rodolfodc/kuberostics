#!/usr/bin/env bash
# Local-only (Art. V). Sourced by mission_stack.sh and map_stack.sh (inside the container, ROS sourced): optional background step that runs
# explore_action_probe.py (read-only diagnostic of the /myRobot/explore action graph) into $1/explore_action_probe.log.
# EXPLORE_PROBE=1 (default) enables it, 0 disables it. EXPLORE_PROBE_INTERVAL_S (default 5). The PID is in $1/explore_action_probe.pid;
# stop_explore_probe kills only that PID.
start_explore_probe() {
  [ "${EXPLORE_PROBE:-1}" = "1" ] || return 0
  python3 /repo/tools/sim_bench/explore_action_probe.py "$1/explore_action_probe.log" --interval "${EXPLORE_PROBE_INTERVAL_S:-5}" \
    > "$1/explore_action_probe.err" 2>&1 &
  EXPLORE_PROBE_PID=$!
  echo "$EXPLORE_PROBE_PID" > "$1/explore_action_probe.pid"
}
stop_explore_probe() {
  [ -n "${EXPLORE_PROBE_PID:-}" ] && kill "$EXPLORE_PROBE_PID" 2>/dev/null
  return 0
}
