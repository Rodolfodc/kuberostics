#!/usr/bin/env bash
# Local-only (Art. V). AUTONOMOUS whole-house mapping run in the House scene: one command, unattended, ends with a verdict table.
# After the single `start` (the operator's button) the script only WATCHES: the robot undocks, leaves the dock pocket, explores with the
# frontier exploration_server through Nav2 (NavigateToPose goals), builds the map with slam_toolbox (loop closing off, as shipped),
# docks by itself when the battery is low and, after CHARGED, the IA368II behaviour goes back to CLEANING and the supervisor resumes
# the exploration. No teleop, no injected event, no hand-edited map, no edit of the third-party checkout or of the scene file.
# ENVIRONMENT actions only (Remote API): the walls and the laser-visible furniture and door leaves are made respondable at run time
# (solid_walls.py only: furniture and doors stay as in the scene). See MAPPING_SIM_VALIDATION.md.
#   demo-map.sh auto     up + stack + run: everything, then the verdict
#   demo-map.sh up       simulator + scene + container; ends with the simulation paused (truth map computed once, cached in the evidence folder)
#   demo-map.sh stack    (re)start the ROS stack on the docked robot, resume, recorder on (env RUN)
#   demo-map.sh run      `start`, watch until the exploration ends (or RUN_TIMEOUT wall s, default 14400), save the map, report
#   demo-map.sh report   re-run the report of the last run (map PNG, metrics, verdict)
#   demo-map.sh stop     stop the container and the simulator started by tools/sim.sh (own PID only)
# Env: RUN (default map1), SLOWDOWN (11), BATTERY_CLOCK_SCALE (3: the battery of /myrobot drains and charges 3x slower per simulation
# second, a bench setting, reported in the verdict), BATTERY_DOCK_THRESHOLD (0.0), MISSION_CONTAINER (mission-map), DOMAIN (95),
# FRONTIER_TIMEOUT_S, EXPLORE_TIMEOUT_S, POCKET_EXIT_TIMEOUT_S (empty), DOCK_COLLISION_CHECK (1), RUN_TIMEOUT, PYBIN (default python3: needs coppeliasim_zmqremoteapi_client, numpy, matplotlib).
# Evidence: <worktree>/.sim/mission-run/logs_$RUN and maps_$RUN (a symlink to the local, gitignored folder).
set -euo pipefail
B="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; R="$(cd "$B/../.." && pwd)"; OUT="$R/.sim/mission-run"
export PYTHONDONTWRITEBYTECODE=1
PYBIN="${PYBIN:-python3}"
RUN="${RUN:-map1}"; L="$OUT/logs_$RUN"; MAPS="$OUT/maps_$RUN"; TRUTH="$OUT/map/truth"
export MISSION_CONTAINER="${MISSION_CONTAINER:-mission-map}" DOMAIN="${DOMAIN:-95}"
C="$MISSION_CONTAINER"
export STACK_SCRIPT=map_stack.sh MONITOR=mission_monitor.py BATTERY_CLOCK_SCALE="${BATTERY_CLOCK_SCALE:-3}"
up() {
  mkdir -p "$OUT/map"
  for f in myRobotLaserFixed.ttm chargingBase.ttm; do [[ -f "$R/.sim/$f" ]] || { echo "missing $R/.sim/$f (local models, not versioned: see models/README.md)" >&2; exit 1; }; done
  "$R/tools/sim.sh" stop >/dev/null 2>&1 || true
  SIM_HEADLESS=0 "$R/tools/sim.sh" start; sleep 12
  $PYBIN "$B/dock_run_sim.py" load-robot
  $PYBIN "$B/bridge_live_setup.py" --no-start                                  # walls solid
  $PYBIN "$B/dock_scene_setup.py" add --x 4.10 --y 5.386 --yaw -90
  $PYBIN "$B/dock_scene_setup.py" dock-robot
  [[ -f "$TRUTH.npz" ]] || $PYBIN "$B/house_truth_map.py" "$TRUTH"
  docker ps -a --format '{{.Names}}' | grep -qx "$C" || "$B/mission_up.sh"
  docker start "$C" >/dev/null
  $PYBIN "$B/dock_run_sim.py" start-paused
}
stack() {
  mkdir -p "$OUT"
  local attempt
  for attempt in 1 2 3; do      # D4: the core bring-up sometimes fails (CORE_START_FAILED, a lifecycle race): restart the stack, up to 3 times
    RUN="$RUN" SLOWDOWN="${SLOWDOWN:-11}" POCKET_EXIT_TIMEOUT_S="${POCKET_EXIT_TIMEOUT_S:-}" "$B/mission_restart.sh"
    timeout 240 bash -c "until grep -q -E 'ALL_ACTIVE|FAILED_CORE' '$L/skeleton.log'; do sleep 3; done" || true
    if grep -q ALL_ACTIVE "$L/skeleton.log"; then echo "stack up (attempt $attempt): lifecycle ALL_ACTIVE"; break; fi
    echo "stack attempt $attempt failed (see $L/skeleton.log)"; cp "$L/skeleton.log" "$L/skeleton_failed_$attempt.log" || true
    [[ $attempt -lt 3 ]] || { echo "stack did not come up in 3 attempts" >&2; exit 1; }
  done
  sleep 5
  timeout 90 "$B/mission_dx.sh" bash -c 'ros2 param get /supervisor explore_on_start; ros2 param get /supervisor battery_dock_threshold; ros2 lifecycle get /exploration_server' > "$L/params_check.txt" 2>&1 || true
  cat "$L/params_check.txt"
}
report() { $PYBIN "$B/map_report.py" "$OUT" "$RUN"; }
run() {
  timeout 90 bash -c "until grep -q 'ia368ii_mode,CHARGED' '$L/timeline.csv' 2>/dev/null; do sleep 2; done" || echo "warning: recorder did not report CHARGED before the start"
  "$B/mission_dx.sh" python3 /repo/tools/sim_bench/dock_live_ctl.py start          # the operator's start button, the only command
  # watch: the supervisor leaves EXPLORING with 'explore succeeded' / 'explore failed' (003-R14), or the timeout
  timeout "${RUN_TIMEOUT:-14400}" bash -c "until grep -q -E 'explore (succeeded|failed)' '$L/timeline.csv'; do sleep 10; done" \
    && echo "exploration ended" || echo "timeout: exploration did not end in ${RUN_TIMEOUT:-14400} s"
  sleep 30    # slam_toolbox redraws every 2 s x slowdown wall seconds: let the last scans reach /map
  mkdir -p "$MAPS"; chmod 777 "$MAPS" || true
  "$B/mission_dx.sh" bash -c 'ros2 service call /myRobot/map/save std_srvs/srv/Trigger' > "$L/map_save.txt" 2>&1 || true
  tail -3 "$L/map_save.txt"
  sleep 5
  report
}
case "${1:-}" in
  auto)    up; stack; run ;;
  up)      up ;;
  stack)   stack ;;
  run)     run ;;
  report)  report ;;
  stop)    docker stop -t 3 "$C" >/dev/null 2>&1 || true; "$R/tools/sim.sh" stop ;;
  *) sed -n 2,23p "$0"; exit 2 ;;
esac
