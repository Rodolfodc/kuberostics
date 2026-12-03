#!/usr/bin/env bash
# Local-only (Art. V). AUTONOMOUS mission runner for the House scene: after the single `start` (the operator's button) the script only
# WATCHES. No joystick, no teleop, no assist script, no synthetic StuckEvent: the only actions are on the ENVIRONMENT (a low box
# dropped in front of the robot by mission_scene_events.py, like a person leaving a toy on the floor). See MISSION_SIM_VALIDATION.md.
# CoppeliaSim runs on the host through tools/sim.sh (GUI mode with the display off), House copy with solid walls + charging base +
# robot docked, kitchen map in the odometry frame, container mission-jazzy (nav2dev:jazzy, 4 CPUs, ROS domain 93), sim_slowdown 11.
# The IA368II battery follows simulation time (ros2 param set /myrobot use_sim_time true + mission_clock.py), nothing patched.
# The copy of this file for presentations lives in ../../demo/ (cp it there; the repository is the source of truth).
#   demo-sim.sh auto       up + stack + run, then the verdict: the whole thing in one command
#   demo-sim.sh up         sim start, scene, map, container (builds it once, ~6 min); ends with the simulation paused
#   demo-sim.sh stack      (re)start the ROS stack on the docked robot, resume the simulation, recorder on (env RUN, default demo)
#   demo-sim.sh run        `start`, timed scene events (env OBSTACLE=0 skips the box), wait for CHARGED after the low-battery dock
#                          or after any dock (env RUN_TIMEOUT wall seconds, default 1500), then the verdict table (logs_$RUN/verdict.md)
#   demo-sim.sh verdict    verdict table of the last run again
#   demo-sim.sh status     timeline tail
#   demo-sim.sh stop       stop the container and the simulator started by tools/sim.sh (own PID only)
# Env: SCENE_ARGS (extra arguments of mission_scene_events.py, e.g. --trap for the U-shaped trap of 3 tall boxes), RUN (default demo), SLOWDOWN (default 11), MISSION_CONTAINER (default mission-jazzy), DOMAIN (default 93).
# Evidence goes to <worktree>/.sim/mission-run/logs_$RUN (a symlink to the local folder of the evidence on this machine).
# Run status: `demo-sim.sh auto` was run END TO END, unattended, from the simulator start to the verdict: `logs_auto6_e2e` (all stages PASS but a recorder race in the boot row, fixed) and `logs_auto7_e2e` (D3 on main: coverage aborted, rest unreached). `stack` and `run` with the D3 fix: `logs_d3fix6`, all 7 stages PASS. In 2 of 7 starts the simulator API hung (S1).
set -euo pipefail
B="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; R="$(cd "$B/../.." && pwd)"; OUT="$R/.sim/mission-run"
export PYTHONDONTWRITEBYTECODE=1
RUN="${RUN:-demo}"; L="$OUT/logs_$RUN"
C="${MISSION_CONTAINER:-mission-jazzy}"
up() {
  mkdir -p "$OUT"
  for f in myRobotLaserFixed.ttm chargingBase.ttm; do [[ -f "$R/.sim/$f" ]] || { echo "missing $R/.sim/$f (local models, not versioned: see models/README.md)" >&2; exit 1; }; done
  "$R/tools/sim.sh" stop >/dev/null 2>&1 || true
  SIM_HEADLESS=0 "$R/tools/sim.sh" start; sleep 12
  python3 "$B/dock_run_sim.py" load-robot
  python3 "$B/bridge_live_setup.py" --no-start
  python3 "$B/dock_scene_setup.py" add --x 4.10 --y 5.386 --yaw -90
  python3 "$B/dock_scene_setup.py" dock-robot
  python3 "$B/dock_scene_map.py" "$OUT/kitchen_map" 0.5 1.8 4.7 5.5 0.8 2.0 4.38 5.0
  python3 "$B/mission_map_rotate.py" "$OUT/kitchen_map" "$OUT/kitchen_map_odom"
  python3 "$B/mission_map_open_pocket.py" "$OUT/kitchen_map_odom"
  docker ps -a --format '{{.Names}}' | grep -qx "$C" || "$B/mission_up.sh"
  docker start "$C" >/dev/null
  python3 "$B/dock_run_sim.py" start-paused
}
stack() {
  # D4 mitigation: a lost first service response can leave lifecycle_manager_core stuck (CORE_START_FAILED, about 1 start in 9);
  # restart the stack, up to 3 tries, and log every retry to logs_$RUN/runner_events.log
  local try
  for try in 1 2 3; do
    RUN="$RUN" SLOWDOWN="${SLOWDOWN:-11}" "$B/mission_restart.sh"
    if timeout 150 bash -c "until grep -q 'ALL_ACTIVE\\|CORE_START_FAILED' '$L/skeleton.log' 2>/dev/null; do sleep 3; done" && grep -q ALL_ACTIVE "$L/skeleton.log"; then
      echo "stack up: lifecycle ALL_ACTIVE (try $try)"; return 0
    fi
    echo "$(date +%T) try $try: no ALL_ACTIVE (CORE_START_FAILED or timeout), restarting the stack" | tee -a "$L/runner_events.log"
  done
  echo "stack did not reach ALL_ACTIVE in 3 tries" >&2; return 1
}
verdict() { python3 "$B/mission_verdict.py" "$L"; }
run() {
  [[ "${OBSTACLE:-1}" == "0" ]] || { python3 "$B/mission_scene_events.py" "$L" ${SCENE_ARGS:-} > "$L/scene_events.log" 2>&1 & }
  # the recorder must have seen the docked, CHARGED robot before the start (else the boot row of the verdict is blank)
  timeout 90 bash -c "until grep -q 'ia368ii_mode,CHARGED' '$L/timeline.csv' 2>/dev/null; do sleep 2; done" || echo "warning: recorder did not report CHARGED before the start"
  "$B/mission_dx.sh" python3 /repo/tools/sim_bench/dock_live_ctl.py start          # the operator's start button, the only command
  for _ in 1 2 3 4 5 6; do   # a cold ros2 CLI can answer before discovery: retry until a publisher is listed
    sleep 5; "$B/mission_dx.sh" bash -c 'ros2 topic info -v /myRobot/stuck' > "$L/stuck_provenance.txt" 2>&1 || true
    grep -q "Publisher count: [1-9]" "$L/stuck_provenance.txt" && break
  done
  # watch: done when a dock (low battery, or the return after a failed coverage) ends in CHARGED, or at the timeout
  timeout "${RUN_TIMEOUT:-1500}" bash -c "until awk -F, '\$3==\"notification\" && \$4==\"DOCKED\"{l=NR} \$3==\"ia368ii_mode\" && \$4==\"CHARGED\" && l && NR>l{f=1} END{exit !f}' '$L/timeline.csv'; do sleep 5; done" \
    && echo "mission ended in CHARGED" || echo "timeout: mission did not reach CHARGED in ${RUN_TIMEOUT:-1500} s"
  jobs -p | xargs -r kill 2>/dev/null || true          # only the scene-events job this shell started
  verdict
}
case "${1:-}" in
  auto)    up; stack; run ;;
  up)      up ;;
  stack)   stack ;;
  run)     run ;;
  verdict) verdict ;;
  status)  tail -15 "$L/timeline.csv" ;;
  stop)    docker stop -t 3 "$C" >/dev/null 2>&1 || true; "$R/tools/sim.sh" stop ;;
  *) sed -n 2,19p "$0"; exit 2 ;;
esac
