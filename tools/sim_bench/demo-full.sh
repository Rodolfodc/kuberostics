#!/usr/bin/env bash
# Local-only (Art. V). ONE launcher to run and WATCH the whole system by hand: CoppeliaSim window VISIBLE, the real ROS stack in a Jazzy
# container (nav:=true mapping:=true cloud:=true real_nodes explore_on_start, with_teleop:=false, sim_slowdown 11), the local k3d cloud
# (MQTT, ingestion, training and twin Jobs, approval, policy store) and the robot FULLY AUTONOMOUS: no teleop, no injected StuckEvent,
# no assist. It reuses the proven scripts: demo-map.sh (simulator, scene, container, mapping stack, recorder, report), map_stack.sh and
# cloud-demo-sim.sh (cloud steps). Run it from a checkout of main (or this branch) in a worktree.
#
#   demo-full.sh up        simulator GUI (display ON), scene, robot on the dock, container, stack, recorder; ends with the sim RUNNING
#   demo-full.sh start     the operator's single start button (IA368II start): the robot undocks and explores by itself
#   demo-full.sh status    what is up, the run log dir, key topics once
#   demo-full.sh panel     prints the log-panel command for this run (tmux, read-only)
#   demo-full.sh rviz      launches RViz in its own container (scripts/rviz.sh -d DOMAIN); needs a graphical session
#   demo-full.sh cloud     cluster status, approval page port-forward hint, MinIO and policy checks
#   demo-full.sh box       OPTIONAL environment event (a low box on the floor in front of the robot while it drives, like a toy);
#                          the only way to get a real stuck on demand; the robot is not touched
#   demo-full.sh train     cloud cycle on the stored stuck events: trap Job, training Job, twin Job (10 to 20 min)
#   demo-full.sh approve   the human step through the approval API (override with a recorded reason when 008-R23 failed);
#                          APPROVE_MODE=manual leaves the click to you (page URL printed)
#   demo-full.sh report    map report of this run (metrics, PNG)
#   demo-full.sh stop      stop OWN processes only: the container, the simulator started by tools/sim.sh, the port-forward, the panel
# Env: RUN (default: the last one, else full-MMDD-HHMM), MISSION_CONTAINER (mainsim-jazzy), DOMAIN (97), SLOWDOWN (11),
#      BATTERY_CLOCK_SCALE (3, bench: the IA368II battery follows simulation time and drains/charges 3x slower), BATTERY_DOCK_THRESHOLD (0.5),
#      NAV_COLLISION_TIME (0.4, bench: RegulatedPurePursuit collision look-ahead, stock 1.0), SIM_DISPLAY (on), CLOUD_SECRETS, WEIGHTS
#      (real = the cloud_sync weights URL points at approved/ from the start, default; withheld = a key that does not exist).
# Bench settings are not product behaviour; what is autonomous and what is not: see the local DEMO_FULL.md (kept out of the repository for now).
set -euo pipefail
B="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; R="$(cd "$B/../.." && pwd)"; OUT="$R/.sim/mission-run"
export PYTHONDONTWRITEBYTECODE=1
export MISSION_CONTAINER="${MISSION_CONTAINER:-mainsim-jazzy}" DOMAIN="${DOMAIN:-97}"
export SLOWDOWN="${SLOWDOWN:-11}" BATTERY_CLOCK_SCALE="${BATTERY_CLOCK_SCALE:-3}" BATTERY_DOCK_THRESHOLD="${BATTERY_DOCK_THRESHOLD:-0.5}"
export NAV_COLLISION_TIME="${NAV_COLLISION_TIME:-0.4}" SIM_DISPLAY="${SIM_DISPLAY:-on}"
C="$MISSION_CONTAINER"; STATE="$OUT/.demo-full-run"
mkdir -p "$OUT"
if [ -z "${RUN:-}" ]; then
  if [ "${1:-}" = up ] || [ ! -s "$STATE" ]; then RUN="full-$(date +%m%d-%H%M)"; else RUN="$(cat "$STATE")"; fi
fi
export RUN; L="$OUT/logs_$RUN"; POLICY_C="/out/logs_$RUN/policy/escape_policy.json"
SECRETS="${CLOUD_SECRETS:-$(cd "$R/.." && pwd)/demo/k8s-rehearsal/.secrets}"
say() { printf '[%s] %s\n' "$(date +%T)" "$*"; }
die() { echo "FAIL: $*" >&2; exit 1; }
dx() { "$B/mission_dx.sh" "$@"; }

up() {
  printf '%s' "$RUN" >"$STATE"
  say "run $RUN: checking the cloud first (cluster, broker, store)"
  "$B/cloud-demo-sim.sh" preflight || die "the cloud is not ready: start it with tools/k3s.sh up (or demo/demo-k8s.sh up) and retry"
  [ -f "$R/.sim/myRobotLaserFixed.ttm" ] && [ -f "$R/.sim/chargingBase.ttm" ] || die "missing models in $R/.sim (see models/README.md)"
  local src; src=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/repo"}}{{.Source}}{{end}}{{end}}' "$C" 2>/dev/null || true)
  if [ -n "$src" ] && [ "$src" != "$R" ]; then
    say "container $C was built from $src, not from $R: removing it (the bench's own container) so it is rebuilt from this tree"
    docker rm -f "$C" >/dev/null
  fi
  say "simulator (window visible), scene, robot, charging base, container (the first time it builds, about 7 min)"
  "$B/demo-map.sh" up
  say "cloud_sync parameters (broker, user, password FILE, weights URL), password file copied into the container only"
  local ip url; ip=$(docker inspect k3d-kuberostics-server-0 --format '{{(index .NetworkSettings.Networks "k3d-kuberostics").IPAddress}}')
  url="http://$ip:30900/policies/approved/escape_policy.json"
  [ "${WEIGHTS:-real}" = real ] || url="http://$ip:30900/policies/approved/not_released_yet.json"
  mkdir -p "$L/spool" "$L/policy"; chmod 777 "$L" "$L/spool" "$L/policy" 2>/dev/null || true
  cat >"$L/cloud_sync.yaml" <<EOF
cloud_sync:
  ros__parameters:
    robot_id: robot1
    mqtt_host: "$ip"
    mqtt_port: 31883
    mqtt_username: robot1
    mqtt_password_file: /run/robot-pw
    weights_url: "$url"
    spool_dir: /out/logs_$RUN/spool
    sync_period_s: 20.0
EOF
  docker cp "$SECRETS/robot-pw" "$C:/run/robot-pw"
  say "ROS stack: nav + SLAM mapping + exploration + cloud_sync + policy strategy, teleop off, recorder on"
  CLOUD=1 STRATEGY=policy POLICY_PATH="$POLICY_C" RESUME=1 "$B/demo-map.sh" stack
  say "battery clock check (the IA368II battery must follow simulation time, up to 90 s)"
  python3 "$B/battery_clock_check.py" "$L" --wait 90 || die "battery clock is NOT on simulation time (see $L/battery_clock.log): the battery would drain on wall time and the dock would start too early. Run: $0 up again"
  # the simulation was left running by mission_restart.sh (resume); the display stays ON
  say "up. The robot is docked and CHARGED, nothing moves until you run: $0 start"
  what_to_open
}

what_to_open() {
  local ip; ip=$(docker inspect k3d-kuberostics-server-0 --format '{{(index .NetworkSettings.Networks "k3d-kuberostics").IPAddress}}' 2>/dev/null || echo 172.22.0.2)
  cat <<EOF

WHAT TO OPEN (run $RUN)
| what | how |
|---|---|
| CoppeliaSim window | already on screen (display ON: the real-time factor is lower than with the display off) |
| log panel (tmux) | $R/scripts/log-panel.sh -r $L   (detach Ctrl-b d; kill: add --kill) |
| RViz | $0 rviz   (needs: xhost +local:  once; same as: $R/scripts/rviz.sh -d $DOMAIN) |
| approval page | $R/tools/k3s.sh -n vacuum-cloud port-forward deployment/approval 18080:8080   then http://127.0.0.1:18080 (user approver, password: key APPROVAL_PASS in $SECRETS/env) |
| policy store check | curl -s http://$ip:30900/policies/approved/escape_policy.json.sha256 |
| stuck events in the cloud | $R/tools/k3s.sh -n vacuum-cloud logs deploy/ingestion --tail=5 |
| robot spool and policy file | $L/spool/stuck_spool.jsonl (root-owned, read it with docker exec $C cat /out/logs_$RUN/spool/stuck_spool.jsonl) and $L/policy/ |
EOF
}

start() {
  python3 "$B/battery_clock_check.py" "$L" || die "battery clock is NOT on simulation time (see $L/battery_clock.log); refusing to start. Run: $0 up again"
  dx python3 /repo/tools/sim_bench/dock_live_ctl.py start
  say "start sent. The robot undocks, leaves the pocket and explores by itself (RTF about 0.1 to 0.2 with the window on)"
}

status() {
  say "run $RUN, logs $L"
  echo "simulator:  $("$R/tools/sim.sh" status 2>&1 | head -1)"
  echo "container:  $(docker ps --filter "name=^$C$" --format '{{.Names}} {{.Status}}' | head -1 || true)"
  echo "cluster:    $("$R/tools/k3s.sh" -n vacuum-cloud get pods --no-headers 2>/dev/null | awk '{printf "%s=%s ", $1, $3}' | cut -c1-200)"
  [ -f "$L/timeline.csv" ] && { echo "last timeline rows:"; tail -4 "$L/timeline.csv" | cut -c1-150; }
  [ -f "$L/samples.csv" ] && echo "last sample: $(tail -1 "$L/samples.csv" | cut -d, -f1-10) (wall_s,sim_s,x,y,yaw,map_x,map_y,battery,mode,submode)"
  [ -f "$L/skeleton.log" ] && sed 's/\x1b\[[0-9;]*m//g' "$L/skeleton.log" | grep -E "policy weights loaded|sync attempt|stuck event .* spooled|Escape finished|explore (succeeded|failed)" | tail -4 | cut -c1-200
  echo "key topics once (a cold ros2 CLI can take a few seconds):"
  timeout 60 "$B/mission_dx.sh" bash -c 'ros2 topic echo --once /myRobot/behaviour/mode std_msgs/msg/String 2>/dev/null | head -1; ros2 topic echo --once /myRobot/behaviour/submode 2>/dev/null | head -3' 2>&1 | head -6 || echo "(topics not answered yet)"
}

panel() {
  echo "$R/scripts/log-panel.sh -r $L"
  echo "(kill the panel session: $R/scripts/log-panel.sh --kill)"
}

rviz() {
  if [ "${1:-}" = print ]; then echo "$R/scripts/rviz.sh -d $DOMAIN"; return; fi
  xhost +local: >/dev/null 2>&1 || echo "note: xhost not available or not allowed; RViz may fail to open a window"
  say "RViz container (--rm); close the window to stop it"
  exec "$R/scripts/rviz.sh" -d "$DOMAIN"
}

cloud() {
  "$R/tools/k3s.sh" -n vacuum-cloud get pods,jobs 2>&1 | cut -c1-150
  what_to_open | sed -n '/approval page/,/stuck events in the cloud/p'
}

box() {
  python3 "$B/mission_scene_events.py" "$L" --delay 0 &
  local pid=$!; say "box script pid $pid (it waits for COVERING/EXPLORING movement, places one low box ahead of the robot, removes it after the escape)"
  wait "$pid"
}

cloud_step() { RUN="$RUN" "$B/cloud-demo-sim.sh" "$1"; }
stop() {
  say "stopping own processes only"
  docker stop -t 3 "$C" >/dev/null 2>&1 && say "container $C stopped" || true
  "$R/tools/sim.sh" stop || true
  if [ -f "$L/port-forward.pid" ]; then kill "$(cat "$L/port-forward.pid")" 2>/dev/null || true; fi
  tmux has-session -t vacuum-panel 2>/dev/null && "$R/scripts/log-panel.sh" --kill || true
  say "stopped. The cluster is left as it is (tools/k3s.sh stop would stop it)"
}

case "${1:-}" in
  up)     up ;;
  start)  start ;;
  status) status ;;
  panel)  panel ;;
  rviz)   shift; rviz "$@" ;;
  cloud)  cloud ;;
  box)    box ;;
  train)  cloud_step train ;;
  approve) cloud_step approve ;;
  report) "$B/demo-map.sh" report ;;
  stop)   stop ;;
  *) sed -n 2,26p "$0"; exit 2 ;;
esac
