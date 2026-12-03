#!/usr/bin/env bash
# Local-only (Art. V). (Re)starts the mission stack in the container mission-jazzy WITHOUT stopping the simulation (a second
# simulation start in one simulator session hangs the Remote API): restart the container (kills the old stack and monitor, it is
# the bench's own container), pause, put the robot back on the dock (the map -> odometry transform is the docked pose), start
# mission_stack.sh, wait, resume, display off, start mission_monitor.py. Env: RUN (label, required), SLOWDOWN (default 5.0),
# BATTERY_DRAIN_SCALE (bench only: multiplies the drain of the IA368II synthetic battery in the container copy, see MISSION_SIM_VALIDATION.md), STRATEGY, POLICY_PATH (passed on), STACK_WAIT (seconds before resume, default 45), MONITOR_S (default 7000).
set -euo pipefail
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN="${RUN:?set RUN}"
export PYTHONDONTWRITEBYTECODE=1
docker restart -t 3 mission-jazzy >/dev/null
timeout 60 python3 "$S/dock_run_sim.py" pause >/dev/null
timeout 60 python3 "$S/dock_run_sim.py" teleport 4.10 5.216 --heading 90
docker exec -d -e ROS_DOMAIN_ID=93 -e RUN="$RUN" -e SLOWDOWN="${SLOWDOWN:-5.0}" -e BATTERY_DRAIN_SCALE="${BATTERY_DRAIN_SCALE:-1}" -e STRATEGY="${STRATEGY:-scripted}" -e POLICY_PATH="${POLICY_PATH:-}" \
  mission-jazzy bash /repo/tools/sim_bench/mission_stack.sh
python3 -c "import time; time.sleep(${STACK_WAIT:-45})"
timeout 60 python3 "$S/dock_run_sim.py" resume
timeout 60 python3 "$S/dock_run_sim.py" display off
"$S/mission_dx.sh" -d python3 /repo/tools/sim_bench/mission_monitor.py "$RUN" "${MONITOR_S:-7000}"
echo "stack $RUN up (slowdown ${SLOWDOWN:-5.0})"
