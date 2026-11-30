#!/usr/bin/env bash
# TensorBoard for the training runs, in the training image (no host install). Open http://127.0.0.1:6006
#   rl/scripts/tensorboard.sh                 # every run under rl/runs, compared on the same charts
#   rl/scripts/tensorboard.sh <run_id> ...    # only these runs
# Charts: rollout/ep_rew_mean (training return), episodes/success_* (rolling training success per class), val/*
# (validation success per class, median time, contacts, free_after) and the PPO losses.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
port="${RL_PORT:-6006}"
if [[ $# -gt 0 ]]; then
  spec=""
  for r in "$@"; do spec+="${spec:+,}${r}:/repo/rl/runs/${r}/tensorboard"; done
  logdir=(--logdir_spec "$spec")
else
  logdir=(--logdir /repo/rl/runs)
fi
echo "TensorBoard on http://127.0.0.1:${port} (Ctrl-C to stop)"
RL_PORT="$port" exec "$here/run.sh" tensorboard "${logdir[@]}" --host 0.0.0.0 --port "$port"
