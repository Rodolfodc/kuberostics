#!/usr/bin/env bash
# Local-only (Art. V). The docking runs: 3 start poses x 2, each a teleport, one DockRobot goal and one UndockRobot
# goal (isolated goals, supervisor not commanding). Needs the stack up and the dock server of dock_run_stack.sh.
# Start poses (world x, y, heading of the robot front): A (3.20, 4.20, 0), B (3.00, 4.45, 180), C (3.35, 4.30, -90).
# Env: PY (python with the zmq client), PREFIX (label prefix), UNDOCK_LIMIT (max_undocking_time, default 30), RUNS.
# Appends one JSON summary per goal to .sim/dockrun/<PREFIX>.jsonl.
set -uo pipefail
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="${PY:?set PY to a python with coppeliasim_zmqremoteapi_client}"
export PYTHONDONTWRITEBYTECODE=1
PREFIX="${PREFIX:-runs}"; OUT="$S/../../.sim/dockrun/$PREFIX.jsonl"
G='source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash; python3 /repo/tools/sim_bench/dock_run_goal.py'
declare -A POSE=([A]="3.20 4.20 0" [B]="3.00 4.45 180" [C]="3.35 4.30 -90")
for run in ${RUNS:-A1 B1 C1 A2 B2 C2}; do
  read -r x y h <<<"${POSE[${run:0:1}]}"
  echo "== $run: teleport $x $y heading $h"
  timeout 60 "$PY" "$S/dock_run_sim.py" teleport "$x" "$y" --heading "$h"
  timeout 420 docker exec simdock-jazzy bash -c "$G dock --label ${PREFIX}_${run}_dock --timeout 330" | tee -a "$OUT"
  timeout 300 docker exec simdock-jazzy bash -c "$G undock --label ${PREFIX}_${run}_undock --timeout 200 --max-undock-s ${UNDOCK_LIMIT:-30}" | tee -a "$OUT"
done
echo MATRIX_DONE
