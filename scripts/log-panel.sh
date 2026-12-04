#!/usr/bin/env bash
# Read-only tmux monitoring panel: one window per theme, one pane per log, to follow a simulator or cloud run.
# Usage: scripts/log-panel.sh [-r <run log dir>] [-s <session name>] [--no-cluster] [--no-ros] [--dry-run] [--no-attach] [--kill]
#   -r DIR        run log directory; default: newest logs_* under $MISSION_RUN_DIR (default <repo>/../mission-run)
#   -s NAME       tmux session name (default vacuum-panel); an existing session is attached, not recreated
#   --no-cluster  skip the cluster window      --no-ros  skip the ROS window
#   --dry-run     print the tmux commands, run nothing
#   --no-attach   build the session but do not attach (tests)
#   --kill        kill ONLY the tmux session named by -s, then exit
# Env: MISSION_RUN_DIR, ROS_CONTAINER (default: auto-detect, else mainsim-jazzy), ROS_DOMAIN_ID (97),
#      SPOOL_DIR (<run>/spool), POLICY_DIR (<run>/policy).
# Strictly read-only: tail/grep/watch on the run dir, kubectl get/logs through tools/k3s.sh, ros2 topic echo/hz.
# Topic names come from specs/000-system/contracts/topics.yaml. tmux: detach Ctrl-b d, scroll Ctrl-b [ (q leaves).
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SESSION=vacuum-panel; RUN=""; CLUSTER=1; ROS=1; DRY=0; KILL=0; ATTACH=1
while [ $# -gt 0 ]; do
  case "$1" in
    -r) RUN="${2:?-r needs a directory}"; shift 2;;
    -s) SESSION="${2:?-s needs a name}"; shift 2;;
    --no-cluster) CLUSTER=0; shift;;
    --no-ros) ROS=0; shift;;
    --dry-run) DRY=1; shift;;
    --no-attach) ATTACH=0; shift;;
    --kill) KILL=1; shift;;
    -h|--help) sed -n 2,13p "$0"; exit 0;;
    *) echo "unknown option: $1" >&2; exit 2;;
  esac
done

if [ "$DRY" = 0 ] && ! command -v tmux >/dev/null 2>&1; then
  echo "tmux is required and is not installed by this script (Docker-first rule: nothing is installed on the host here)." >&2; exit 127
fi

TM() {  # run or print one tmux command
  if [ "$DRY" = 1 ]; then printf 'tmux'; printf ' %q' "$@"; printf '\n'; else tmux "$@"; fi
}

if [ "$KILL" = 1 ]; then TM kill-session -t "$SESSION"; exit 0; fi

if [ -z "$RUN" ]; then
  BASE="${MISSION_RUN_DIR:-$REPO/../mission-run}"
  if [ -z "${MISSION_RUN_DIR:-}" ] && [ ! -d "$BASE" ]; then  # inside a git worktree: use the main checkout
    MAIN="$(git -C "$REPO" rev-parse --path-format=absolute --git-common-dir 2>/dev/null || true)"
    [ -z "$MAIN" ] || BASE="$(dirname "$MAIN")/../mission-run"
  fi
  RUN="$(ls -dt "$BASE"/logs_*/ 2>/dev/null | head -n 1 || true)"
  [ -n "$RUN" ] || { echo "no logs_* directory under $BASE (use -r)" >&2; exit 1; }
  RUN="${RUN%/}"
  echo "run dir picked (newest): $RUN"
fi
[ -d "$RUN" ] || { echo "not a directory: $RUN" >&2; exit 1; }
RUN="$(cd "$RUN" && pwd)"
SPOOL="${SPOOL_DIR:-$RUN/spool}"; POLICY="${POLICY_DIR:-$RUN/policy}"
# kubectl wrapper: K3S_SH, else this checkout's; a git worktree has no .k3s/kubeconfig, so fall back to the main checkout's.
K3S="${K3S_SH:-$REPO/tools/k3s.sh}"
if [ -z "${K3S_SH:-}" ] && [ ! -f "$REPO/.k3s/kubeconfig" ]; then
  MAINGIT="$(git -C "$REPO" rev-parse --path-format=absolute --git-common-dir 2>/dev/null || true)"
  MAINREPO="${MAINGIT:+$(dirname "$MAINGIT")}"
  if [ -n "$MAINREPO" ] && [ "$MAINREPO" != "$REPO" ] && [ -x "$MAINREPO/tools/k3s.sh" ] && [ -f "$MAINREPO/.k3s/kubeconfig" ]; then
    K3S="$MAINREPO/tools/k3s.sh"
  fi
fi
[ "$CLUSTER" = 0 ] || echo "k3s wrapper: $K3S"
DOMAIN="${ROS_DOMAIN_ID:-97}"

if [ "$DRY" = 0 ] && tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "session $SESSION exists: attaching (detach Ctrl-b d, scroll Ctrl-b [)"
  [ "$ATTACH" = 0 ] || exec tmux attach -t "$SESSION"
  exit 0
fi

# tail -F waits for a missing file, so a pane starts showing once the file appears.
# Every path goes through printf %q; watch gets its command as ONE quoted argument.
q() { printf '%q' "$1"; }
tl() { printf 'tail -n 40 -F %s 2>&1' "$(q "$RUN/$1")"; }
WATCH() { printf 'watch -n2 %s' "$(q "$1")"; }
FILTER='mode=|submode|StuckEvent|Escape|dock|undock|pocket_exit|policy'

BUILDING=0
cleanup() {  # a half-built session is removed (only our own name) and the failure is explicit
  rc=$?
  if [ "$BUILDING" = 1 ] && [ "$DRY" = 0 ] && [ "$rc" != 0 ]; then
    tmux kill-session -t "$SESSION" 2>/dev/null || true
    echo "log-panel: building session $SESSION failed (exit $rc); the half-built session was removed" >&2
  fi
}
trap cleanup EXIT
first=1; WIN=""
win() {  # win NAME: first call creates the session, later calls add a window; panes: pane TITLE CMD
  WIN="$1"
  if [ "$first" = 1 ]; then TM new-session -d -s "$SESSION" -n "$WIN" -x 220 -y 60 "sleep 3600"; first=2
    TM set-option -t "$SESSION" remain-on-exit on; BUILDING=1
  else TM new-window -t "$SESSION:" -n "$WIN" "sleep 3600"; fi
  TM set-window-option -t "$SESSION:$WIN" pane-border-status top
  TM set-window-option -t "$SESSION:$WIN" remain-on-exit on  # per window: new windows do not inherit the session setting
  PANES=0
}
pane() {  # pane TITLE CMD: the first pane reuses the window's placeholder (respawn), others split
  local title="$1" cmd="$2"
  if [ "$PANES" = 0 ]; then TM respawn-pane -k -t "$SESSION:$WIN" "$cmd"
  else TM split-window -t "$SESSION:$WIN" "$cmd"; fi
  TM select-pane -t "$SESSION:$WIN" -T "$title"
  PANES=$((PANES + 1))
  TM select-layout -t "$SESSION:$WIN" tiled
}

win robot
pane "skeleton.log" "$(tl skeleton.log)"
pane "transitions (filtered)" "$(tl skeleton.log) | grep --line-buffered -E '$FILTER'"
pane "timeline.csv (last 8)" "$(WATCH "$(printf 'tail -n 8 %q' "$RUN/timeline.csv")")"

win bridges
pane "bridge_scan.log" "$(tl bridge_scan.log)"
pane "bridge_odom.log" "$(tl bridge_odom.log)"
pane "battery_clock.log" "$(tl battery_clock.log)"
pane "scene_events.log" "$(tl scene_events.log)"

win cloud
pane "cloud_events.csv" "$(tl cloud_events.csv)"
pane "cloud_sync.log" "$(tl cloud_sync.log)"
pane "spool count" "$(WATCH "printf 'spool files: %s\\n' \"\$(ls -1 $(q "$SPOOL") 2>/dev/null | wc -l)\"")"
pane "policy dir" "$(WATCH "ls -lt $(q "$POLICY") 2>&1 | head -n 15")"

if [ "$CLUSTER" = 1 ]; then
  win cluster
  pane "ingestion logs" "$(q "$K3S") -n vacuum-cloud logs -f deploy/ingestion 2>&1 || echo \"exited: cluster not reachable (is the k3d cluster up?)\""
  pane "approval logs" "$(q "$K3S") -n vacuum-cloud logs -f deploy/approval 2>&1 || echo \"exited: cluster not reachable (is the k3d cluster up?)\""
  pane "pods" "$(WATCH "$(q "$K3S") -n vacuum-cloud get pods 2>&1")"
  pane "jobs" "$(WATCH "$(q "$K3S") -n vacuum-cloud get jobs 2>&1")"
fi

if [ "$ROS" = 1 ]; then
  CT="${ROS_CONTAINER:-}"
  if [ -z "$CT" ] && command -v docker >/dev/null 2>&1; then
    CT="$(docker ps --format '{{.Names}}' 2>/dev/null | grep -E 'jazzy|lyrical' | head -n 1 || true)"
  fi
  CT="${CT:-mainsim-jazzy}"
  SRC='for f in /opt/ros/*/setup.bash /ws/install/setup.bash /workspace/install/setup.bash /ros_ws/install/setup.bash; do [ -f "$f" ] && . "$f"; done'
  rosx() { printf "docker exec -e ROS_DOMAIN_ID=%q -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST %q bash -c %q" "$DOMAIN" "$CT" "$SRC; $1"; }
  win ros
  pane "/scan hz" "$(rosx 'ros2 topic hz /scan') || echo \"exited: ROS container or topic not reachable\""
  pane "/myRobot/behaviour/mode" "$(rosx 'while true; do ros2 topic echo --once /myRobot/behaviour/mode; sleep 1; done')"
  pane "/myRobot/behaviour/submode" "$(rosx 'while true; do ros2 topic echo --once /myRobot/behaviour/submode; sleep 1; done')"
fi

TM select-window -t "$SESSION:robot"
echo "detach: Ctrl-b d | scroll: Ctrl-b [ (arrows/PgUp, q to leave) | next window: Ctrl-b n | kill: $0 -s $SESSION --kill"
BUILDING=0
if [ "$DRY" = 0 ] && [ "$ATTACH" = 1 ]; then exec tmux attach -t "$SESSION"; fi
