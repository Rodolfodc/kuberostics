#!/usr/bin/env bash
# Local-only (Art. V). Mission B driver on the host: restarts the stack (mission_restart.sh), sends `start`, runs the pocket-exit
# assist when COVERING begins and, 60 s later, the stuck (PROVOKE=inject: synthetic StuckEvent, default; push: teleop push, which makes coverage fail first; none). Everything after that (escape, resume,
# battery interrupt, dock, CHARGED) is the supervisor's. Env: RUN (required), SLOWDOWN (11.0), BATTERY_DRAIN_SCALE (0.1),
# STRATEGY, POLICY_PATH. Output goes to .sim/mission-run/logs_$RUN/.
set -euo pipefail
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; RUN="${RUN:?set RUN}"
L="$S/../../.sim/mission-run/logs_$RUN"
export SLOWDOWN="${SLOWDOWN:-11.0}" BATTERY_DRAIN_SCALE="${BATTERY_DRAIN_SCALE:-0.1}"
"$S/mission_restart.sh"
timeout 120 bash -c "until grep -q ALL_ACTIVE '$L/skeleton.log'; do sleep 3; done"
sleep 12
"$S/mission_dx.sh" -d bash -c "python3 /repo/tools/sim_bench/mission_exit_pocket.py 1.1 300 > /out/logs_$RUN/exit_pocket.log 2>&1"
"$S/mission_dx.sh" python3 /repo/tools/sim_bench/dock_live_ctl.py start
timeout 200 bash -c "until grep -q 'CLEANING/COVERING' '$L/timeline.csv'; do sleep 3; done"
sleep 60
case "${PROVOKE:-inject}" in
  push)   "$S/mission_dx.sh" -d bash -c "python3 /repo/tools/sim_bench/mission_provoke_stuck.py 300 200 > /out/logs_$RUN/provoke.log 2>&1" ;;
  inject) "$S/mission_dx.sh" -d bash -c "python3 /repo/tools/sim_bench/mission_inject_stuck.py 0 > /out/logs_$RUN/inject.log 2>&1" ;;
esac
echo "mission $RUN driven; the supervisor continues on its own"
