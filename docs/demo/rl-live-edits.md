# Live-edit cookbook for the RL escape training

Eight small edits for the presentation. Every command below was run as written, from a clean checkout of this branch, in the
training image (`rl/run.sh`, `--cpus=4`, no simulator), and the runtimes and outputs are the ones measured on this machine
(2026-12-03). Companion: [`rl-explained.md`](rl-explained.md) explains what each piece is.

| # | Edit | What you change | Measured runtime | What to look at |
|---|---|---|---|---|
| 1 | Baseline run | nothing (a short PPO run and its evaluation) | 87 s + 20 s | validation line, `policy` row of the table |
| 2 | Reward weight (show the effect) | `rl/configs/env_v1.yaml:25` | 86 s + 26 s | per-class success, contacts, `free_after`; a failing unit test |
| 3 | PPO hyperparameter | `rl/configs/ppo_short_footprint_base_link.yaml:21` | 87 s | `list_runs.py --compare` |
| 4 | Evolution strategy run | CLI flags `--generations`, `--seed` | 33 s and 102 s, plus 25 s | validation per generation; test table |
| 5 | ES noise size, and one ES step by hand | `rl/configs/es_demo.yaml:17`; `--sigma` of the toy | 125 s; 1 s | `train_score` column; the step stays `lr` |
| 6 | Footprint (Q-18) | CLI flag `--footprint-offset-x` | 16 s | the `spin_baseline` row |
| 7 | Tampered weights and the CHARGED gate | CLI flag `--tamper` | 1 s | `PolicyInference.load` reason, `LoadGate` lines |
| 8 | Pictures of one episode | CLI flag `--seed` | 2 s | the PNG files |

## 0. Before going live

All commands run **from the repository root**, in a shell where `docker` works. Nothing is installed on the host except
Docker; `python3 rl/scripts/list_runs.py` only reads text files and needs no packages.

| Check | Command | Expected |
|---|---|---|
| Training image is already built | `time rl/run.sh python -c "print('warm')"` | `warm` in about 1 s. If it starts a `docker build` instead, that takes minutes: do it before the talk |
| Files exist | `ls rl/configs/es_demo.yaml rl/scripts/{es_step_demo,weights_check,episode_frames}.py` | all four listed (they are added by this branch; they are not on `main` before it merges) |
| Tests pass (optional) | `rl/run.sh python -m pytest -q` | all pass, 81 s |
| Working tree is clean | `git status --short` | empty. The revert of every edit is `git checkout -- <file>`; then `git diff --stat` must print nothing |

**If your shell was restarted or you skipped an edit.** The variables `BASE` and `ES` must exist before edits 2 to 8. Set them
by hand from the line `run <run id>` that edits 1 and 4 print, or from the newest run of that name:

```bash
BASE=$(ls rl/runs | grep demo_base | tail -1)
ES=$(ls rl/runs | grep es_demo_s2 | tail -1)   # right after edit 4 only: after edit 5 the newest es_demo_s2 is the sigma 0.30 run
```

How the demo is built:

- Training uses the **short** configuration `ppo_short_footprint_base_link.yaml` with `--total-timesteps 40000` (the full
  recorded runs are 1 M steps). About 500 steps/s, so 40,000 steps are about 80 s.
- The robot footprint is the pessimistic one (`base_link`), the one where a plain spin is *not* enough. See edit 6.
- The training and evaluation numbers are deterministic **on this machine with this image**: the same command gave the same
  validation lines and evaluation rows in two full passes. Another machine may differ, and so may the runtimes. Run ids and
  every sha256 differ on every run (the run id is inside `weights.json`); only the match or mismatch pattern is reproducible.
- Every run lands in `rl/runs/<run_id>/` (gitignored). A run id starts with its timestamp, so
  `ls rl/runs | grep <name> | tail -1` is always the newest run of that name, even after a rehearsal.
- `record.json` of a run made with an edited, uncommitted file shows `git_dirty_files` above 0. That is correct and is the
  point of recording it.

**Scale caveat, say it out loud.** The demo numbers are not comparable with the README's 96 %: a 40,000-step PPO run
reaches a validation success of about 64 %, checkpoints are chosen on only 200 validation episodes, and the test table
uses 50 episodes per class (95 % intervals of about +-7 points). Differences of a few points in these tables are noise.
The recorded results (1 M steps, 1000 validation episodes, 250 test episodes per class, 3 seeds) are in
`rl/README.md` and section 5 of `rl-explained.md`.

## 1. Baseline run

**Goal.** Have a trained policy to compare against, and see the two output tables (validation during training, test at the
end) that every other edit is compared with.

**Edit.** None.

```bash
rl/run.sh python scripts/train.py --config configs/ppo_short_footprint_base_link.yaml --total-timesteps 40000 --name demo_base
BASE=$(ls rl/runs | grep demo_base | tail -1)
rl/run.sh python scripts/evaluate.py --run $BASE --per-class 50 --tag demo_base
```

(`rl/run.sh` runs inside `/repo/rl`, hence `scripts/...` and `configs/...`; `ls rl/runs` is from the repository root on
the host. The training prints a lot of PPO tables; add `2>&1 | grep -E '^run |^\[eval|^done'` to keep only the lines below.)

**Runtime.** Training 87 s (82 s inside the script, 498 steps/s), evaluation 20 s (1000 episodes, 4 workers).

**Look at.**

```text
run 20261203-110615_demo_base_s1_740691
[eval] steps=30000 val success=0.640 {'corner': 0.7, 'leg': 0.78, 'gap': 0.18, 'wall': 0.9} median_t=1.60s *best*
[eval] steps=40960 val success=0.635 {'corner': 0.7, 'leg': 0.62, 'gap': 0.34, 'wall': 0.88} median_t=1.60s
done: {... 'steps_per_s': 497.9, ... 'parity': {'rows': 300, 'max_logit_error': 3.5e-07, ..., 'ok': True}, ...}
```

| config | corner | leg | gap | wall | all (95 % CI) | median s | contacts | free_after |
|---|---|---|---|---|---|---|---|---|
| script_primary | 74.0 % | 80.0 % | 0.0 % | 92.0 % | 61.5 % (54.6 to 68.0) | 2.40 | 16.14 | 10.0 % |
| script_full | 86.0 % | 86.0 % | 88.0 % | 96.0 % | 89.0 % (83.9 to 92.6) | 2.60 | 29.64 | 10.5 % |
| spin_baseline | 4.0 % | 26.0 % | 44.0 % | 0.0 % | 18.5 % (13.7 to 24.5) | 0.80 | 31.62 | 0.0 % |
| **policy** (PPO, 40 k steps) | 78.0 % | 64.0 % | 34.0 % | 84.0 % | **65.0 %** (58.2 to 71.3) | 1.80 | 16.17 | 6.5 % |
| policy_fallback | 82.0 % | 66.0 % | 68.0 % | 88.0 % | 76.0 % (69.6 to 81.4) | 1.90 | 43.97 | 6.5 % |

Talking points: the policy after a minute of training is about level with the scripted primary phase (65.0 % against 61.5 %,
the intervals overlap) and far above a plain spin, but below `script_full`; the `parity ... ok: True` in `done:` is the export check against SB3; `free_after` is
lower for the policy than for the script, the same pattern that makes 008-R23 "not met" in the recorded results.

**Revert.** Nothing to revert. Remove the runs with `rm -r rl/runs/<id>` if you want a clean registry (they are local).

## 2. Change a reward weight and see the effect (the "show the effect" edit)

**Goal.** Make contact ten times more expensive, train with the same seed and the same step count, and compare.

**Edit.** `rl/configs/env_v1.yaml`, line 25, `  contact: -0.1` becomes `  contact: -1.0` (reward section, lines 23 to 28).

```bash
sed -i 's/^  contact: -0.1$/  contact: -1.0/' rl/configs/env_v1.yaml && git diff --stat | tail -1   # must say: 1 file changed
rl/run.sh python scripts/train.py --config configs/ppo_short_footprint_base_link.yaml --total-timesteps 40000 --name demo_contact1
CONTACT=$(ls rl/runs | grep demo_contact1 | tail -1)
rl/run.sh python -m pytest tests/test_env2d.py -k reward -q          # fails on purpose, see below
git checkout -- rl/configs/env_v1.yaml && git status --short         # must print nothing
rl/run.sh python scripts/evaluate.py --run $BASE --run $CONTACT --per-class 50 --tag contact
python3 rl/scripts/list_runs.py --compare $BASE $CONTACT
```

Check that `git diff --stat` says `1 file changed` **before** training. A `sed` pattern that matches nothing changes
nothing silently: in a first attempt during this work it did exactly that, and the run produced the same config hash
(`740691e0526d`) and identical validation lines as the baseline (which is, incidentally, a good determinism demonstration).
Training must show a **different config hash**: `a5704f...` instead of `740691...`.

**Runtime.** Training 86 s, the failing test 2 s, evaluation 26 s.

**Look at (measured, one seed, 40,000 steps).**

| run (policy phase) | corner | leg | gap | wall | all (95 % CI) | median s | contact steps | free_after |
|---|---|---|---|---|---|---|---|---|
| contact -0.1 (baseline) | 78.0 % | 64.0 % | 34.0 % | 84.0 % | 65.0 % (58.2 to 71.3) | 1.80 | 16.17 | 6.5 % |
| contact -1.0 | 86.0 % | 32.0 % | 50.0 % | 80.0 % | 62.0 % (55.1 to 68.4) | 1.95 | 17.38 | 1.5 % |

Validation during training: baseline 0.635, edited 0.605.

Honest reading to give: **the expected effect did not appear at this budget.** Contact steps did not go down (16.2 to
17.4), overall success moved by 3 points, inside the interval. Per class, the leg class halved (64 % to 32 %) and gap and
corner went up. With one seed and 50 episodes per class that is not a result you can explain with a mechanism, and none was
tested. What the edit does show is the workflow: change a weight, train, evaluate on identical episodes, read a table.
A fair test would repeat three seeds at 1 M steps (about 40 min each, the recorded configuration).

Two things to point at:

- `list_runs.py --compare` prints `config keys that differ: none` for this edit, because the reward lives in
  `env_v1.yaml`, not in the train config. Read the `cfg` (config hash) column instead: `740691e0526d` against `a5704f386ec8`.
  The hash covers the env file, the robot file and the train config.
- The unit test `tests/test_env2d.py::test_reward_terms_on_a_hand_case` hard-codes the old weight and fails:

  ```text
  E       assert (-1.009051016082799 == -0.11 ± 0.01
  tests/test_env2d.py:256: AssertionError
  FAILED tests/test_env2d.py::test_reward_terms_on_a_hand_case
  ```

  That is the test doing its job: reward weights are part of the contract in spec 008-R06.

**Revert.** `git checkout -- rl/configs/env_v1.yaml`, then `git status --short` prints nothing. The evaluation can run
before or after the revert: success is geometric, not reward-based.

## 3. Change a PPO hyperparameter

**Goal.** Raise the entropy coefficient (more random exploration) and see that the registry records exactly what changed.

**Edit.** `rl/configs/ppo_short_footprint_base_link.yaml`, line 21, `  ent_coef: 0.01` becomes `  ent_coef: 0.05`.

```bash
sed -i 's/^  ent_coef: 0.01$/  ent_coef: 0.05/' rl/configs/ppo_short_footprint_base_link.yaml && git diff --stat | tail -1
rl/run.sh python scripts/train.py --config configs/ppo_short_footprint_base_link.yaml --total-timesteps 40000 --name demo_ent05
git checkout -- rl/configs/ppo_short_footprint_base_link.yaml && git status --short
ENT=$(ls rl/runs | grep demo_ent05 | tail -1)
python3 rl/scripts/list_runs.py --compare $BASE $ENT
```

Other lines of the same file you could use instead (not run for this guide): `learning_rate: 0.0003` (line 22), `n_steps`, `batch_size`, `n_epochs`
(lines 16 to 18), `net_arch_pi` (line 23; not run here: the ES stage reads exactly two hidden layers, `train_es.py:actor_modules`, so keep two).

**Runtime.** 87 s.

**Look at.**

```text
[eval] steps=30000 val success=0.625 {'corner': 0.92, 'leg': 0.52, 'gap': 0.38, 'wall': 0.68} median_t=2.00s *best*
[eval] steps=40960 val success=0.595 {'corner': 0.92, 'leg': 0.32, 'gap': 0.44, 'wall': 0.7} median_t=2.00s
config keys that differ:
  ppo.ent_coef                     0.01 | 0.05
last validation point of each run:
  ..._demo_base_...   steps 40960  succ 0.635  median_t 1.600  contacts 17.290  free_after 0.075
  ..._demo_ent05_...  steps 40960  succ 0.595  median_t 2     contacts 19.015  free_after 0.055
```

Reading: validation 0.635 to 0.595, corners better (0.70 to 0.92), walls worse, median time 1.6 s to 2.0 s. One seed at
40 k steps: report it as "no evidence of an improvement". The README's recorded entropy experiments (1 M steps) also found no
variant outside the spread of the base seeds. This time the config differs in a *train-config* key, so `--compare` names it.

**Revert.** `git checkout -- rl/configs/ppo_short_footprint_base_link.yaml`.

## 4. The evolution strategy stage

**Goal.** Run stage 2 of the pipeline on the PPO policy of edit 1: perturb the weights, score on argmax success, keep what
improves on validation.

**Edit.** None to files; the flags are `--generations N` (stop exactly at N, ignoring the time cap) and `--seed`.
`rl/configs/es_demo.yaml` is a small configuration made for this talk: 8 candidates per generation, 20 episodes per
candidate, 4 workers, 200 validation episodes (the recorded `es_base_link.yaml`: 64 candidates, 100 episodes, 12 workers,
1000 validation episodes).

```bash
rl/run.sh python scripts/train_es.py --config configs/es_demo.yaml --init $BASE --generations 5
rl/run.sh python scripts/train_es.py --config configs/es_demo.yaml --init $BASE --generations 25 --seed 2
ES=$(ls rl/runs | grep es_demo_s2 | tail -1)
rl/run.sh python scripts/evaluate.py --run $BASE --run $ES --per-class 50 --tag es
```

`--init` needs a string that matches exactly one PPO run, hence the full id in `$BASE`.

**Runtime.** 5 generations 33 s, 25 generations 102 s, evaluation 25 s.

**Look at.** The 5-generation run (seed 1):

```text
[eval] gen=0 val=0.640 {'corner': 0.7, 'leg': 0.78, 'gap': 0.18, 'wall': 0.9} train_score=nan *best*
[eval] gen=1 val=0.630 ... train_score=0.771
[eval] gen=5 val=0.655 {'corner': 0.7, 'leg': 0.82, 'gap': 0.16, 'wall': 0.94} train_score=0.674 *best*
```

`gen=0` is the PPO policy itself (0.640). The 25-generation run (seed 2) wanders (validation 0.595 to 0.705, best at
generation 10) and the test table is:

| policy phase | corner | leg | gap | wall | all (95 % CI) | contact steps | free_after |
|---|---|---|---|---|---|---|---|
| PPO only (edit 1) | 78.0 % | 64.0 % | 34.0 % | 84.0 % | 65.0 % (58.2 to 71.3) | 16.17 | 6.5 % |
| PPO then 25 ES generations | 78.0 % | 66.0 % | 54.0 % | 84.0 % | **70.5 %** (63.8 to 76.4) | 14.53 | 5.0 % |

How to say it: the ES stage lifted the gap class (34 % to 54 %) and the overall rate by 5.5 points, within the intervals.
Be careful with the word "improved": the checkpoint was **selected on 200 validation episodes among 26 candidates**, so
it is partly selection noise; the recorded pipeline uses 1000 validation episodes, 64 candidates and 100 episodes per
candidate, and gets 96 %.
`train_score` is the ES fitness (mean of `1 + 0.3 * unused time share` per escape); it is on train seeds and noisy.

**Revert.** Nothing changed.

## 5. ES noise size (`sigma`), and one ES step by hand

**Goal.** See what the perturbation size does, then see the arithmetic of one generation on a three-number toy.

**Edit.** `rl/configs/es_demo.yaml`, line 17, `  sigma: 0.05` becomes `  sigma: 0.30`.

```bash
sed -i 's/^  sigma: 0.05 /  sigma: 0.30 /' rl/configs/es_demo.yaml && git diff --stat | tail -1
rl/run.sh python scripts/train_es.py --config configs/es_demo.yaml --init $BASE --generations 25 --seed 2
git checkout -- rl/configs/es_demo.yaml && git status --short
rl/run.sh python scripts/es_step_demo.py
rl/run.sh python scripts/es_step_demo.py --sigma 1.0 | tail -4
```

(The `sed` pattern has a trailing space because line 17 has a comment after the number. Do **not** reassign `ES` after this
edit: edits 7 and 8 were measured on the `sigma 0.05` run of edit 4.)

**Runtime.** ES run 125 s (against about 100 s with `sigma 0.05`); each toy run 1 s.

**Look at.** Same seed, same start, same 25 generations; only sigma changes:

| ES run, 25 generations, seed 2 | sigma 0.05 (edit 4) | sigma 0.30 (this edit) |
|---|---|---|
| mean `train_score` over the run (range) | 0.72 (0.44 to 0.87) | 0.39 (0.28 to 0.54) |
| best validation success (generation) | 0.705 (10) | 0.690 (2) |
| validation success at generation 25 | 0.680 | 0.615 |
| test, policy phase, all classes (50 per class) | 70.5 % (63.8 to 76.4) | 68.5 % (61.8 to 74.5) |
| test, gap / wall | 54.0 % / 84.0 % | 34.0 % / 94.0 % |
| wall time | 102 s | 125 s |

Reading: with `sigma 0.30` every candidate is a much worse policy than the current one (mean fitness 0.39 against 0.72), so the
ranking carries little information about useful directions; the run still found a validation peak early (generation 2,
0.690) and then drifted down. The test difference (68.5 % against 70.5 %) is inside the intervals, so the safe statement is
"larger noise gave a lower fitness during the search and no better policy". Both runs start from the PPO policy
(65.0 % on the same test episodes). The recorded configuration uses `sigma 0.05`.

The toy (`rl/scripts/es_step_demo.py`, the same `EvolutionStrategy` class): with `--sigma 1.0` the fitness numbers and the
gradient estimate change by a factor 10 (`[0.734, -2.899, 2.875]` to `[0.073, -0.290, 0.288]`) but
`theta after one Adam step` is `[0.1, -0.1, 0.1]` in both cases. Ranks make the update independent of the fitness scale
and Adam makes the first step exactly `lr` per weight, so **sigma changes which direction wins, not the step length**.

**Revert.** `git checkout -- rl/configs/es_demo.yaml`.

## 6. Where is the robot's body? (Q-18)

**Goal.** Show why the footprint decides whether the problem is hard, with a flag and no retraining.

**Edit.** The flag `--footprint-offset-x 0.07` of `evaluate.py` (the equivalent file edit is `rl/configs/robot.yaml`,
`footprint: offset_x_m`). The policy was trained with the disc on `base_link` (offset 0.0); this evaluates it with the disc on
the wheel axle (0.07), and the script and the spin baseline too.

```bash
rl/run.sh python scripts/evaluate.py --run $BASE --per-class 50 --footprint-offset-x 0.07 --tag axle
```

**Runtime.** 16 s.

**Look at** (the output also prints `CROSS-CHECK: the policy was trained with {...0.0} and is evaluated here with {...0.07}`):

| config | `base_link` disc (edit 1) | axle disc (this edit) |
|---|---|---|
| spin_baseline (always turn left) | 18.5 % | **100.0 %** |
| script_full | 89.0 % | 100.0 % |
| script_primary | 61.5 % | 71.0 % |
| policy | 65.0 % | 86.0 % |
| policy_fallback | 76.0 % | 100.0 % |

Reading: when the disc is centred on the axle, turning in place never touches anything and "always turn left" solves every
episode, so that case cannot tell a learned policy from a spin. This is why all headline numbers use the `base_link` disc,
and why Q-18 (which is the real robot?) is an open question that only CoppeliaSim can settle.

**Revert.** Nothing changed.

## 7. Tampered weights and the CHARGED gate

**Goal.** Show the safety chain on a real exported file: sha256 binding, then the load gate.

**Edit.** The flag `--tamper` flips one byte inside the first weight matrix of a copy (under `rl/runs/tamper_demo/`) and
leaves the sidecar alone.

```bash
rl/run.sh python scripts/weights_check.py --run $ES
rl/run.sh python scripts/weights_check.py --run $ES --tamper | head -7
```

**Runtime.** 1 s each.

**Look at.** Untouched file:

```text
file sha256   72afe9812b76...de56c
sidecar       72afe9812b76...de56c  weights.json
layers        [(64, 43, 'tanh'), (64, 64, 'tanh'), (8, 64, 'linear')]
PolicyInference.load -> ok=True reason=''
LoadGate mode=CLEANING    goal_running=False -> ('skip', 'mode is CLEANING, weights load only in CHARGED')
LoadGate mode=AUTODOCKING goal_running=False -> ('skip', 'mode is AUTODOCKING, weights load only in CHARGED')
LoadGate mode=CHARGING    goal_running=False -> ('skip', 'mode is CHARGING, weights load only in CHARGED')
LoadGate mode=CHARGED     goal_running=True  -> ('skip', 'a goal is running')
LoadGate mode=CHARGED     goal_running=False -> ('load', 'weights changed')
```

Tampered copy:

```text
file sha256   409ac8a488b2...   (differs)
sidecar       72afe9812b76...
PolicyInference.load -> ok=False reason='sha256 mismatch: file 409ac8a488b2, sidecar 72afe9812b76'
```

Reading: the same classes the robot runs (`PolicyInference`, `LoadGate`) with no torch. One byte of difference is rejected;
only the last line (CHARGED, no goal running, file changed) allows a load. In the ROS node, `PolicyHolder.poll` adds that a
rejected file keeps the weights already loaded.

**Revert.** Nothing to revert; the copy is under the gitignored `rl/runs/`.

## 8. Pictures of one episode

**Goal.** Show what the policy and the script actually do in one stuck situation, with no window and no display.

**Edit.** The flag `--seed` (a test-split seed, 20000 to 20999; the class is `seed mod 4`: 0 corner, 1 leg, 2 gap, 3 wall).

```bash
rl/run.sh python scripts/episode_frames.py --run $ES --seed 20000
rl/run.sh python scripts/episode_frames.py --run $ES --seed 20001
```

**Runtime.** 2 s each. Output: `rl/runs/frames/<seed>_{policy,script}_{start,end}.png` (720x720).

**Look at.**

```text
policy seed 20000 class corner success True  time 1.5 s  contact steps 0
script seed 20000 class corner success True  time 2.3 s  contact steps 0
policy seed 20001 class leg    success False time None s  contact steps 49
script seed 20001 class leg    success False time None s  contact steps 33
```

Seed 20000 shows the policy faster than the script. Seed 20001 is a failure of **both**: in the policy picture the robot
spins in place against the leg (command `v 0.00, w 1.00`, 49 contact steps), the "argmax locks on one refused action"
failure of `rl-explained.md` section 4. In the HUD the line `phase fallback` at 5.0 s only means the 5 s policy budget
is over; no fallback sweep is run in the policy-only evaluation. With a display, `RL_GUI=1 rl/run.sh python scripts/evaluate.py
--watch $ES` opens a live window (see `rl/README.md`); that window was **not** run for this guide.

**Revert.** Nothing changed.

## Cleaning up after a rehearsal

```bash
git status --short              # only files you meant to change
git checkout -- rl/configs      # discards any leftover config edit
ls rl/runs                      # local run directories; delete the ones you do not want with rm -r
```

## If something goes wrong live

| Symptom | Cause | Fix |
|---|---|---|
| `init 'x' matches 2 runs with a best checkpoint` or `run 'x' matches 2 runs` | Two runs contain the string | Use the full run id: `BASE=$(ls rl/runs \| grep demo_base \| tail -1)` |
| Training prints the same config hash and the same numbers as the baseline | The `sed` matched nothing | `git diff --stat` must show 1 file; check the exact line with `sed -n 25p rl/configs/env_v1.yaml` |
| `rl/run.sh` pauses for minutes | The image tag changed and Docker is rebuilding | Run the warm-up in section 0 before the talk |
| `ls rl/runs` is long | Rehearsal runs | Pipe through `tail -1` as above; deleting runs is safe, they are gitignored |
| `$BASE` or `$ES` is empty, or edits 7 and 8 show different shas | New shell, or `ES` recomputed after edit 5 (newest `es_demo_s2` is the sigma 0.30 run) | Set the variables as in section 0 |
| A test fails after an edit | Reward weights and robot numbers are asserted by tests (008-R06, `test_robot_definition.py`) | Expected for edit 2; revert the file |
