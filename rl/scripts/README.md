# rl/scripts/

Entry points, run inside the training image with `rl/run.sh python scripts/<name>.py ...` (from `rl/`; the paths are relative
to `/repo/rl` in the container).

## Resources

| File | Purpose | Main arguments (from the header) |
|---|---|---|
| `train.py` | PPO training in `EscapeEnv2D`, records the run (008-R11) | `--config`, `--seed`, `--total-timesteps`, `--name` |
| `train_es.py` | fine-tunes a PPO actor with the evolution strategy on the argmax success | `--config`, `--seed`, `--init`, `--generations` |
| `evaluate.py` | compares the policy with `EscapeScript` on the same held-out seeds, per class (008-R20); optional window | `--run`, `--weights`, `--per-class`, `--split`, `--watch`, `--render` |
| `export.py` | writes the weights JSON, its `.sha256` sidecar and `golden.json` from a checkpoint, checks parity (008-R12) | see header |
| `list_runs.py` | prints and compares the run registry; standard library only | see header |
| `action_histogram.py` | diagnosis of a failing class: which actions a policy takes | see header |
| `train_job.py` | cloud training Job: traps to PPO to evolution strategy to export to candidate (009b-R14) | via `scripts/render-job.sh training` |
| `twin_job.py` | cloud digital-twin Job: evaluation of a candidate on held-out traps (009b-R15, D-33) | via `scripts/render-job.sh twin` |
| `tensorboard.sh` | TensorBoard on `rl/runs` at `http://127.0.0.1:6006` | `rl/scripts/tensorboard.sh [run_id ...]` |

## Related

[`rl/README.md`](../README.md) (how to train, record, compare), [`configs/`](../configs/README.md), [`escape_rl/`](../escape_rl/README.md), [`deploy/k8s`](../../deploy/k8s/README.md) (Job templates).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Training in the foreground | blocks the terminal | `RL_DETACH=1 RL_NAME=<name>` and `docker logs -f <name>` |
| The repo is mounted read-only | only `rl/runs` is writable | write outputs there |
| Not run for this README | arguments come from file headers | check `--help` before long runs |
