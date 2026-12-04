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

# k3s wrapper: K3S_SH override, and the worktree fallback to the main checkout (temp repo, nothing real touched).
o="$(K3S_SH=/x/k3s.sh "$HERE/log-panel.sh" --dry-run -r "$T/mr/logs_new" --no-ros)"
echo "$o" | grep -q '^k3s wrapper: /x/k3s.sh' || fail "K3S_SH not honoured"
echo "$o" | grep -q 'exited:.*cluster.*not.*reachable' || fail "no exit reason on cluster panes"
M="$T/main"; mkdir -p "$M/scripts" "$M/tools" "$M/.k3s"
cp "$HERE/log-panel.sh" "$M/scripts/"; printf '#!/bin/sh\n' >"$M/tools/k3s.sh"; chmod +x "$M/tools/k3s.sh"
touch "$M/.k3s/kubeconfig"
git -C "$M" init -q; git -C "$M" -c user.email=t@t -c user.name=t add tools scripts
git -C "$M" -c user.email=t@t -c user.name=t commit -q -m x
git -C "$M" worktree add -q "$T/wt" -b wtb
o="$("$T/wt/scripts/log-panel.sh" --dry-run -r "$T/mr/logs_new" --no-ros)"
echo "$o" | grep -q "^k3s wrapper: $M/tools/k3s.sh" || fail "worktree fallback not used: $(echo "$o" | grep 'k3s wrapper')"
o="$("$M/scripts/log-panel.sh" --dry-run -r "$T/mr/logs_new" --no-ros)"
echo "$o" | grep -q "^k3s wrapper: $M/tools/k3s.sh" || fail "main checkout wrapper"

# Awkward run-dir name (apostrophe, semicolon, space): dry-run quoting, and a marker file proves nothing was executed.
EVIL="$T/it's; touch $T/PWNED #x"
mkdir -p "$EVIL"; touch "$EVIL/skeleton.log"
out3="$("$HERE/log-panel.sh" --dry-run -r "$EVIL" --no-cluster --no-ros)"
echo "$out3" | grep -q "PWNED" || fail "evil name missing from dry-run output"

if command -v tmux >/dev/null 2>&1; then
  S="lp-test-$$"
  trap 'tmux kill-session -t "$S" 2>/dev/null || true; for i in $(seq 1 20); do tmux kill-session -t "$S-$i" 2>/dev/null || true; done; rm -rf "$T"' EXIT
  "$HERE/log-panel.sh" --no-attach -r "$EVIL" -s "$S" --no-cluster --no-ros >/dev/null
  sleep 1
  [ "$(tmux list-windows -t "$S" | wc -l)" = 3 ] || fail "evil-name session windows"
  [ ! -e "$T/PWNED" ] || fail "run-dir name was executed"
  tmux kill-session -t "$S"
  for i in $(seq 1 20); do
    "$HERE/log-panel.sh" --no-attach -r "$T/mr/logs_new" -s "$S-$i" --no-cluster --no-ros >/dev/null || fail "build $i failed"
    n="$(tmux list-windows -t "$S-$i" 2>/dev/null | wc -l)"; [ "$n" = 3 ] || fail "loop $i: $n windows"
    tmux kill-session -t "$S-$i"
  done
  # Full build: cluster window (k3s.sh may fail at once) and ROS window (no such container) must survive.
  for i in $(seq 1 20); do
    ROS_CONTAINER=lp-no-such-container "$HERE/log-panel.sh" --no-attach -r "$T/mr/logs_new" -s "$S-$i" >/dev/null || fail "full build $i failed"
    n="$(tmux list-windows -t "$S-$i" 2>/dev/null | wc -l)"; [ "$n" = 5 ] || fail "full loop $i: $n windows"
    tmux kill-session -t "$S-$i"
  done
  echo "PASS: real tmux, evil name and 20 builds with 3 windows each, 20 full builds with 5 windows each"
else
  echo "SKIP: tmux not installed, real-tmux tests"
fi
