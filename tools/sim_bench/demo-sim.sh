#!/usr/bin/env bash
# Local-only (Art. V). Reproduces the mission sequence that worked (MISSION_SIM_VALIDATION.md): CoppeliaSim on the host through
# tools/sim.sh (GUI mode, display off), House copy with solid walls + charging base + robot docked, kitchen map in the odometry frame,
# container mission-jazzy (nav2dev:jazzy, 4 CPUs, ROS domain 93), sim_slowdown 11, IA368II battery drain x0.1 (bench only).
# The copy of this file for presentations lives in ../../demo/ (cp it there; the repository is the source of truth).
#   demo-sim.sh up        sim start, scene, map, container (build once, ~6 min); ends with the simulation paused
#   demo-sim.sh stack     (re)start the ROS stack on the docked robot, resume the simulation, recorder on (env RUN, default demo)
#   demo-sim.sh start     `start`: undock, then coverage (supervisor); `assist` right after it turns the robot into the open kitchen
#   demo-sim.sh assist    pocket-exit assist (needed after the undock, defect D3)
#   demo-sim.sh stuck     inject a synthetic StuckEvent while COVERING (supervisor-driven escape, then coverage resumes)
#   demo-sim.sh dock      request docking (`stop` command); the supervisor also does it at battery 0.50
#   demo-sim.sh status    timeline tail
#   demo-sim.sh stop      stop the container and the simulator started by tools/sim.sh (own PID only)
set -euo pipefail
B="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; R="$(cd "$B/../.." && pwd)"; OUT="$R/.sim/mission-run"
export PYTHONDONTWRITEBYTECODE=1
case "${1:-}" in
  up)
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
    docker ps -a --format '{{.Names}}' | grep -qx mission-jazzy || "$B/mission_up.sh"
    docker start mission-jazzy >/dev/null
    python3 "$B/dock_run_sim.py" start-paused ;;
  stack)
    RUN="${RUN:-demo}" SLOWDOWN="${SLOWDOWN:-11.0}" BATTERY_DRAIN_SCALE="${BATTERY_DRAIN_SCALE:-0.1}" "$B/mission_restart.sh"
    timeout 120 bash -c "until grep -q ALL_ACTIVE '$OUT/logs_${RUN:-demo}/skeleton.log'; do sleep 3; done"; echo "stack up: lifecycle ALL_ACTIVE" ;;
  start)  "$B/mission_dx.sh" python3 /repo/tools/sim_bench/dock_live_ctl.py start ;;
  assist) "$B/mission_dx.sh" python3 /repo/tools/sim_bench/mission_exit_pocket.py 1.1 300 ;;
  stuck)  "$B/mission_dx.sh" python3 /repo/tools/sim_bench/mission_inject_stuck.py 0 ;;
  dock)   "$B/mission_dx.sh" python3 /repo/tools/sim_bench/dock_live_ctl.py stop ;;
  status) tail -15 "$OUT/logs_${RUN:-demo}/timeline.csv" ;;
  stop)   docker stop -t 3 mission-jazzy >/dev/null 2>&1 || true; "$R/tools/sim.sh" stop ;;
  *) sed -n 2,16p "$0"; exit 2 ;;
esac
