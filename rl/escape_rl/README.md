# rl/escape_rl/

The importable package behind the learned escape policy (spec 008): the 2D Gymnasium environment, the agents that drive it for
evaluation, the evolution strategy, the export of weights, and the logic of the cloud Jobs. It imports the shared policy modules
(`vacuum_coverage.core.escape_policy`, `escape_script`) through `PYTHONPATH`, so training and the robot cannot drift apart.

## Modules

| File | Role |
|---|---|
| `robot.py` | loads `configs/robot.yaml`, the single source of robot numbers |
| `env2d.py` | `EscapeEnv2D`, the Gymnasium environment (008-R01 to R07) |
| `kinematics.py`, `geometry.py`, `laser2d.py` | differential drive about the axle centre; segments, discs, ray casting; simulated laser with noise, dropout, delay |
| `scenarios.py` | the four stuck classes made of primitives, started in contact (008-R05) |
| `agents.py` | `EscapeScript` and the policy as agents, with or without the scripted fallback (008-R10) |
| `es.py` | evolution strategy on the actor weights, scored on the argmax (008-R13) |
| `evaluation.py` | aggregation for the report: success rate with confidence interval, time to success (008-R20) |
| `export.py` | exports the actor to the weights file of 008-R12 and the golden vectors |
| `runlog.py` | one directory per run under `rl/runs/` and a registry line in `index.csv` (008-R11) |
| `cloud.py`, `object_store.py` | logic of the training and twin Jobs (009b-R13 to R15); object storage over MinIO or a local directory |
| `render.py`, `viewer.py` | optional window, off unless asked |

## Related

[`rl/README.md`](../README.md), [`configs/`](../configs/README.md), [`scripts/`](../scripts/README.md), [`tests/`](../tests/README.md), [`src/vacuum_coverage`](../../src/vacuum_coverage/README.md) (the shared modules, the `escape_server` loader).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Robot number in code | breaks `test_robot_definition.py` | put it in `configs/robot.yaml` |
| Window code | needs pygame and a display | keep it optional; headless runs never load it |
| Not checked in CoppeliaSim | the 2D model is not calibrated | read the results caveats in `rl/README.md` |
