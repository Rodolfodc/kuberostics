# deploy/cloud/trap_generator/

Turns stored stuck events into `trap.v1` scenarios (009b-R12) and assigns each to the train or the held-out split (R13).
Idempotent: runs by hand or as a suspended CronJob, reads `stuck-raw/` and writes `traps/stuck/` in MinIO.

## Resources

| File | Kind | Purpose |
|---|---|---|
| `traps.py` | job entry point | `stuck-raw/` to `traps/stuck/`; env `S3_ENDPOINT`, `S3_ACCESS_KEY`, `S3_SECRET_KEY`, `SCHEMA_PATH`, `TRAP_RADIUS_M` (2.0), `LASER_OFFSETS` (JSON, optional) |
| `traps_core.py` | pure logic | stuck event to trap, deterministic (same event, same bytes); laser offsets per robot model (`myrobot`, `p3dx`) |
| `split.py`, `split_vectors.json` | pure logic, data | held-out rule: first hex digit of `sha256(trap_id)` in `d` to `f` (about 19 %); test vectors |
| `test_traps_core.py` | tests | pure tests |
| `Dockerfile` | image | build from the repository root: `docker build -f deploy/cloud/trap_generator/Dockerfile -t vacuum-cloud-trap-generator:local .` |

## Related

[`../README.md`](../README.md), `rl/envs/traps.py` (trap to environment start), `rl/envs/split.py` (verbatim copy of `split.py`),
`specs/000-system/contracts/schemas/trap.v1.schema.json`, `scripts/test-cloud-services.sh`.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Changing the split rule | producer, training Job and twin disagree | change `split.py` and `rl/envs/split.py` together, update the vectors |
| The CronJob is suspended | nothing runs on a schedule | run once with `tools/k3s.sh -n vacuum-cloud create job --from=cronjob/trap-generator trap-generator-manual` |
