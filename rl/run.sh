#!/usr/bin/env bash
# Runs a command inside the training image (Docker first; nothing is installed on the host).
#   rl/run.sh python -m pytest            # tests (from /repo/rl)
#   rl/run.sh python scripts/train.py --config configs/ppo_v1.yaml
#   RL_GUI=1 rl/run.sh python scripts/evaluate.py --watch <run id>   # optional window on the host display (off by default)
#   RL_DETACH=1 RL_NAME=train_ppo_s1 rl/run.sh python scripts/train.py ...   # background; `docker logs -f <name>`
# The repo is mounted read-only; only rl/runs is writable. CPU and memory are limited so the machine stays usable
# (the llama-server keeps the GPU: this image has no GPU access). Git is not in the image, so the host passes the
# commit and the dirty flag, which train.py records with every run (008-R11).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/.." && pwd)"
# The image tag follows the Dockerfile and requirements, so a change of either rebuilds it on the next run.
img="${RL_IMAGE:-escape-rl:$(cat "$here/Dockerfile" "$here/requirements.txt" | sha256sum | cut -c1-10)}"
if ! docker image inspect "$img" >/dev/null 2>&1; then
  docker build -q -t "$img" "$here" >/dev/null
fi
mkdir -p "$here/runs"
sha="$(git -C "$repo" rev-parse HEAD 2>/dev/null || echo unknown)"
dirty="$(git -C "$repo" status --porcelain -- rl src/vacuum_coverage 2>/dev/null | wc -l | tr -d ' ')"
args=(--user "$(id -u):$(id -g)" --cpus="${RL_CPUS:-4}" --memory="${RL_MEMORY:-4g}"
  -e HOME=/tmp -e COVERAGE_FILE=/tmp/.coverage -e OMP_NUM_THREADS=1 -e MKL_NUM_THREADS=1
  -e "RL_GIT_SHA=$sha" -e "RL_GIT_DIRTY_FILES=$dirty"
  -e PYTHONPATH=/repo/rl:/repo/src/vacuum_coverage
  -v "$repo:/repo:ro" -v "$here/runs:/repo/rl/runs:rw" -w /repo/rl)
# RL_GUI=1: show the optional window (train.py --render, evaluate.py --watch) on the host X server. Off by default.
if [[ "${RL_GUI:-0}" == "1" ]]; then
  if [[ -z "${DISPLAY:-}" ]]; then echo "RL_GUI=1 needs DISPLAY (a desktop session); see rl/README.md, Watching the robot" >&2; exit 2; fi
  args+=(-e "DISPLAY=$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix:ro --hostname "$(hostname)")
  [[ -n "${XAUTHORITY:-}" && -f "${XAUTHORITY}" ]] && args+=(-e XAUTHORITY=/tmp/.Xauthority -v "$XAUTHORITY:/tmp/.Xauthority:ro")
fi
[[ -n "${RL_PORT:-}" ]] && args+=(-p "127.0.0.1:${RL_PORT}:${RL_PORT}")
if [[ "${RL_DETACH:-0}" == "1" ]]; then
  exec docker run -d --name "${RL_NAME:?set RL_NAME for a detached run}" "${args[@]}" "$img" "$@"
fi
exec docker run --rm "${args[@]}" "$img" "$@"
