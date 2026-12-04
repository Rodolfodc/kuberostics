#!/usr/bin/env bash
# Test of scripts/log-panel.sh --dry-run against a temp dir with fake logs. Needs no tmux, Docker or cluster.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
mkdir -p "$T/mr/logs_old" "$T/mr/logs_new"
touch "$T/mr/logs_old/skeleton.log"; sleep 1; touch "$T/mr/logs_new/skeleton.log"
fail() { echo "FAIL: $*" >&2; exit 1; }
before="$(find "$T" | sort | md5sum)"

out="$(MISSION_RUN_DIR="$T/mr" ROS_CONTAINER=fakectr "$HERE/log-panel.sh" --dry-run -s t1)"
echo "$out" | grep -q "run dir picked (newest): $T/mr/logs_new" || fail "newest dir not picked"
for w in robot bridges cloud cluster ros; do echo "$out" | grep -q "^tmux .*-n $w " || fail "window $w"; done
n_win=$(echo "$out" | grep -c -E '^tmux (new-session|new-window)'); [ "$n_win" = 5 ] || fail "windows=$n_win"
n_pane=$(echo "$out" | grep -c -E '^tmux (respawn-pane|split-window)'); [ "$n_pane" = 18 ] || fail "panes=$n_pane"
n_title=$(echo "$out" | grep -c 'select-pane .* -T '); [ "$n_title" = "$n_pane" ] || fail "titles=$n_title"
[ "$(echo "$out" | grep -c 'pane-border-status top')" = 5 ] || fail "border status"
echo "$out" | grep -q '/myRobot/behaviour/submode' || fail "submode topic"
for v in publish apply delete patch rollout restart "service call" "topic pub" "kubectl exec"; do
  echo "$out" | grep -qi -- "$v" && fail "forbidden verb: $v"
done

out2="$("$HERE/log-panel.sh" --dry-run -r "$T/mr/logs_old" --no-cluster --no-ros)"
[ "$(echo "$out2" | grep -c -E '^tmux (new-session|new-window)')" = 3 ] || fail "no-cluster/no-ros windows"
echo "$out2" | grep -q 'k3s.sh' && fail "cluster present with --no-cluster"
[ "$(find "$T" | sort | md5sum)" = "$before" ] || fail "run dir modified"
bash -n "$HERE/log-panel.sh"
echo "PASS: log-panel dry-run"
