# vacuum_coverage/test/data

Fixtures for `test_escape_policy.py`: a synthetic weights file, its hash sidecar and golden outputs. Not a trained policy.

## What it does

`test_escape_policy.py` loads `synthetic_policy.json` through `PolicyInference.load` and compares logits and actions with `golden.json`, computed in float64 pure Python independently of numpy.

## Layout

| File | Role | Main classes/functions | Pure or ROS |
|---|---|---|---|
| `generate_synthetic_policy.py` | regenerates the three files below (seeded, deterministic); run from `src/vacuum_coverage`: `python3 test/data/generate_synthetic_policy.py` | uses `ObservationBuilder` | pure script |
| `synthetic_policy.json` | weights, format `vacuum-escape-policy/1`, 43 inputs, 8 actions, 3 layers | data | data |
| `synthetic_policy.json.sha256` | sidecar hash checked by the load gate | data | data |
| `golden.json` | 240 rows of observation, logits, action | data | data |

## Specs and requirements

008-R08, R13, R16 (spec 008).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Changing observation constants in `escape_policy.py` | tests fail on stale goldens | regenerate with the script and review the diff |
| Editing the JSON by hand | sidecar hash mismatch | always regenerate |
