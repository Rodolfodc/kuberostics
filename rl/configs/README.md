# rl/configs/

YAML files that define a run. One file per kind of run; the whole file is copied into the run directory and hashed with the
environment and robot files, so a changed number is a new hash in the run record. Keep the old file when you change a reward weight.

## Resources

| File | Kind | Purpose |
|---|---|---|
| `robot.yaml` | robot | the single source of every robot number of the 2D environment; `tests/test_robot_definition.py` fails if it diverges from the simulator profile |
| `env_v1.yaml` | environment | the 2D escape environment (008-R01 to R07): horizon, rewards, scenarios |
| `env_v1_light_contact.yaml`, `env_v1_weak_time.yaml` | environment variants | contact penalty ten times smaller; time penalty -0.002 and contact -0.01 (both are diagnoses, see the headers) |
| `ppo_v1.yaml` | PPO | starting values of the policy training, not tuned |
| `ppo_short.yaml` | PPO | a few-minute run to prove the pipeline end to end, not a result |
| `ppo_v1_footprint_base_link.yaml` and the variants `_anneal`, `_anneal_hold`, `_ent03`, `_full_val`, `_light_contact`, `_weak_time` | PPO | `ppo_v1` with the pessimistic footprint (disc on `base_link`, Q-18); `_anneal` and `_anneal_hold` change the entropy schedule; the others differ in the keys of the file (read the diff); `_full_val` is the set of three PPO runs (seeds 1 to 3) that `es_base_link.yaml` starts from |
| `ppo_short_footprint_base_link.yaml` | PPO | short run with the `base_link` footprint |
| `es_base_link.yaml` | evolution strategy | tunes the PPO actor on the argmax success (`escape_rl/es.py`); recorded pipelines are in its header |
| `cloud_job.yaml` | Job budget | CPU, time and data of the cloud training and twin Jobs (009b-R14, R15) |

Use: `rl/run.sh python scripts/train.py --config configs/ppo_v1.yaml` (from [`rl/README.md`](../README.md)).

## Related

[`escape_rl/`](../escape_rl/README.md) reads them, [`scripts/`](../scripts/README.md) takes `--config`, results and the footprint question (Q-18) are in [`rl/README.md`](../README.md).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Editing a number in place | the old run's hash no longer matches its file | copy to a new name instead |
| Robot numbers in an env file | not allowed | put them in `robot.yaml` |
| `_ent03`, `_full_val`, `_light_contact`, `_weak_time` | their first comment line repeats the base file's; the difference is in the keys, not described in a header | diff against `ppo_v1_footprint_base_link.yaml` before relying on one |
