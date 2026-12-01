#!/usr/bin/env bash
# Local-only (Art. V). Restarts the stack in simdock-jazzy WITHOUT stopping the simulation (in this setup a second
# simulation start in one simulator session hangs the Remote API): pause, put the robot back on the dock (the map frame
# is the odometry start frame), start dock_run_stack.sh, resume, display off. With SIGNAL_TIMEOUT set (non-stock run)
# it also overrides signal_timeout_s of dock_pose_estimator. Env: PY (python with the
# zmq client), SIGNAL_TIMEOUT (optional; empty = stock value, scaled by sim_slowdown).
set -euo pipefail
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="${PY:?set PY to a python with coppeliasim_zmqremoteapi_client}"
export PYTHONDONTWRITEBYTECODE=1
docker restart -t 3 simdock-jazzy >/dev/null
timeout 60 "$PY" "$S/dock_run_sim.py" pause >/dev/null
timeout 60 "$PY" "$S/dock_run_sim.py" teleport 4.10 5.216 --heading 90
docker exec -d simdock-jazzy bash /repo/tools/sim_bench/dock_run_stack.sh
python3 -c "import time; time.sleep(40)"
timeout 60 "$PY" "$S/dock_run_sim.py" resume
timeout 60 "$PY" "$S/dock_run_sim.py" display off
[[ -z "${SIGNAL_TIMEOUT:-}" ]] && exit 0
docker exec -e TO="$SIGNAL_TIMEOUT" simdock-jazzy bash -c '
source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash
for t in deactivate cleanup; do timeout 30 ros2 lifecycle set /dock_pose_estimator $t; done
timeout 30 ros2 param set /dock_pose_estimator signal_timeout_s $TO
for t in configure activate; do timeout 30 ros2 lifecycle set /dock_pose_estimator $t; done
timeout 20 ros2 param get /dock_pose_estimator signal_timeout_s'
