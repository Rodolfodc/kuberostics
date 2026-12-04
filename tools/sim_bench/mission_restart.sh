#!/usr/bin/env bash
# Local-only (Art. V). (Re)starts the mission stack in the mission container WITHOUT stopping the simulation (a second
# simulation start in one simulator session hangs the Remote API): restart the container (kills the old stack and monitor, it is
# the bench's own container), pause, put the robot back on the dock (the map -> odometry transform is the docked pose), start
# mission_stack.sh, wait, resume, display off, start mission_monitor.py. It never commands the robot.
# Env: RUN (label, required), SLOWDOWN (default 11), MISSION_CONTAINER (default mission-jazzy), DOMAIN (default 93),
# BATTERY_SIM_TIME (default 1: the IA368II battery runs on simulation time, see mission_stack.sh), STRATEGY, POLICY_PATH (passed
# on), STACK_SCRIPT (default mission_stack.sh; demo-map.sh uses map_stack.sh), MONITOR (default mission_monitor.py), STACK_WAIT (seconds before resume, default 45), MONITOR_S (default 7000).
set -euo pipefail
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN="${RUN:?set RUN}"
C="${MISSION_CONTAINER:-mission-jazzy}"; DOM="${DOMAIN:-93}"
export PYTHONDONTWRITEBYTECODE=1
docker restart -t 3 "$C" >/dev/null
timeout 60 python3 "$S/dock_run_sim.py" pause >/dev/null
timeout 60 python3 "$S/dock_run_sim.py" teleport 4.10 5.216 --heading 90
docker exec -d -e ROS_DOMAIN_ID="$DOM" -e RUN="$RUN" -e SLOWDOWN="${SLOWDOWN:-11}" -e BATTERY_SIM_TIME="${BATTERY_SIM_TIME:-1}" \
  -e POCKET_EXIT_TIMEOUT_S="${POCKET_EXIT_TIMEOUT_S:-}" -e STRATEGY="${STRATEGY:-scripted}" -e POLICY_PATH="${POLICY_PATH:-}" -e BATTERY_CLOCK_SCALE="${BATTERY_CLOCK_SCALE:-1}" -e BATTERY_DOCK_THRESHOLD="${BATTERY_DOCK_THRESHOLD:-0.0}" -e DOCK_COLLISION_CHECK="${DOCK_COLLISION_CHECK:-1}" -e LAUNCH_FILE="${LAUNCH_FILE:-/repo/tools/sim_bench/map_skeleton.launch.py}" -e FRONTIER_TIMEOUT_S="${FRONTIER_TIMEOUT_S:-900.0}" -e EXPLORE_TIMEOUT_S="${EXPLORE_TIMEOUT_S:-100000.0}" -e RESUME="${RESUME:-1}" -e CLOUD="${CLOUD:-0}" -e CLOUD_PARAMS="${CLOUD_PARAMS:-}" -e NAV_COLLISION_TIME="${NAV_COLLISION_TIME:-}" -e CLOUD_STANDALONE="${CLOUD_STANDALONE:-0}" "$C" bash /repo/tools/sim_bench/${STACK_SCRIPT:-mission_stack.sh}
python3 -c "import time; time.sleep(${STACK_WAIT:-45})"
timeout 60 python3 "$S/dock_run_sim.py" resume
[ "${SIM_DISPLAY:-off}" = "on" ] || timeout 60 python3 "$S/dock_run_sim.py" display off     # SIM_DISPLAY=on keeps the simulator window drawing (CPU cost, RTF drops)
"$S/mission_dx.sh" -d python3 /repo/tools/sim_bench/${MONITOR:-mission_monitor.py} "$RUN" "${MONITOR_S:-7000}"
echo "stack $RUN up (slowdown ${SLOWDOWN:-11})"
