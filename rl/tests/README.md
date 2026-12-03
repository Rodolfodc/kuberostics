# rl/tests/

pytest suite of `rl/`, about a minute. Run: `rl/run.sh python -m pytest` (config in `rl/pytest.ini`, `testpaths = tests`).

## Tests

| File | Covers | Requirements |
|---|---|---|
| `test_env2d.py` | the environment, its parts and the scripted adapter | 008-R01 to R07, R10 |
| `test_robot_definition.py` | `robot.yaml` agrees with the simulator profile and the shared escape modules | 008-R02, R03, R08, R09 |
| `test_export_parity.py` | exported weights reproduce SB3's logits through the numpy `PolicyInference` | 008-R12, R13 |
| `test_es.py` | the evolution strategy | 008-R11, R13 |
| `test_entropy_anneal.py` | the optional entropy schedule | 008-R11 |
| `test_run_recording.py` | a run leaves a complete record and a registry line | 008-R11 |
| `test_cloud_jobs.py` | what the training and twin Jobs read, upload and let pass (a directory stands in for MinIO) | 009b-R13 to R15 |
| `test_traps.py` | traps as environment starts, and the split | 009b-R12, R13 |
| `test_render.py` | the optional window, headless | |
| `conftest.py` | shared fixtures | |

## Related

[`rl/README.md`](../README.md), [`escape_rl/`](../escape_rl/README.md), spec `008-rl-escape`.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `test_robot_definition.py` | reads `src/vacuum_sim_bridge` and `vacuum_coverage` read-only | run through `rl/run.sh`, which mounts the repo |
| Not run for this README | the table comes from the module docstrings | |
