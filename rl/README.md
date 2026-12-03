# rl/: learned escape policy (spec 008)

Trains a small neural-network policy that gets the vacuum robot out of a stuck position (corner, chair leg, narrow
gap, wall), and compares it with the scripted `EscapeScript` of spec 005. Training happens in a fast 2D simulation
(decision D-29); CoppeliaSim is used only to check the 2D model and to validate the result. The scripted escape stays
the fallback, and the policy is cut if it does not beat it (008-R23).

Everything runs in Docker (`rl/Dockerfile`, Python 3.12, CPU torch). Nothing is installed on the host.

```bash
rl/run.sh python -m pytest                       # all tests of rl/ (about a minute)
rl/run.sh python scripts/train.py --config configs/ppo_v1.yaml          # one training run (foreground)
RL_DETACH=1 RL_NAME=ppo_s1 rl/run.sh python scripts/train.py ...        # background; docker logs -f ppo_s1
```

## How the robot is defined

The robot is defined in one file, `configs/robot.yaml`. The 2D environment reads every robot number from it
(`escape_rl/robot.py`), and `tests/test_robot_definition.py` loads the simulator profile
(`src/vacuum_sim_bridge/vacuum_sim_bridge/profile.py`, read-only) and fails if the two disagree. The same test checks
the action table, the 30 sectors, the 2.0 m cap and the escape budgets against the shared modules
(`vacuum_coverage.core.escape_policy`, `escape_script`).

### What the 2D model keeps (and how)

| Part | Real robot (CoppeliaSim model) | In the 2D environment |
|---|---|---|
| Body | custom round vacuum, the brief says radius 0.18 m | a disc of radius 0.18 m (`footprint`) |
| Drive | two wheels, radius 0.05 m, 0.20 m apart | differential drive; the pose that moves is the **axle centre** (the middle of the wheel axle) |
| Where `base_link` is | the model origin, 0.07 m **behind** the axle centre | same: `base_link` = axle centre minus 0.07 m along the heading. The laser and the odometry are at `base_link` |
| Speed limits | the wheel bridge clips to 0.5 m/s and 90 deg/s, and zeroes the wheels after 0.5 s with no command | the same caps, and the same 0.5 s timeout inside the kinematics |
| Wheel response | the wheels do not reach the commanded speed at once; measured turn rate is only 0.64 to 0.72 of the command (Q-20) | each wheel follows a first-order lag (`tau_s`) with a gain for the straight part (`k_lin`) and for the turning part (`k_ang`). These three numbers are drawn at random in every episode within the ranges of `configs/env_v1.yaml`, so the policy cannot depend on one value. They are not calibrated yet (008-R19) |
| Laser | 452 beams from -90 to +90.4 deg (0.4 deg apart), 0.055 to 10 m, a miss is `inf`, **no rear coverage** | 452 rays cast from `base_link` against the 2D obstacles with numpy. Per episode: Gaussian noise, random dropped beams (they read `inf`), and a delay of 0 or 1 control step |
| What the policy sees | `ObservationBuilder` v1 on `/scan` and odometry | the **same class** (`vacuum_coverage.core.escape_policy`, D-31), fed with the simulated scan and a noisy odometry pose. 43 numbers: 30 laser sectors (minimum range, capped at 2 m), the previous action (one-hot of 8), elapsed time, and displacement since the start |
| What the policy does | `escape_server` publishes `(v, w)` at 10 Hz | one of 8 actions every 0.1 s: forward, reverse, left, right and four arcs, at 0.15 m/s and 1.0 rad/s (the speeds `EscapeScript` uses, so the comparison is fair) |
| Success | the front sector (+-0.35 rad) reads at least 0.40 m, tested with the same `scan_utils.sector_min` | the same call on the simulated scan, for the policy and for the script |

One control step is 0.1 s of simulated time, integrated in 10 sub-steps of 0.01 s.

### What is simplified

- The world is flat and made of primitives: wall segments, boxes (as four segments) and round legs. The real House has
  furniture of every shape, and the laser plane at z = 0.16 m cuts through them at different places.
- Contact is "the move is refused": if a sub-step would make the disc overlap an obstacle, the pose does not change
  and the step counts as a contact step. There is no sliding along a wall and no bounce. The simulator contact check
  (008-R19 c) will decide whether this should change.
- Odometry is the true motion plus a small random error (0 to 2 % per episode). Wheels spinning against an obstacle
  do not show up as motion in the 2D odometry, while the real wheel odometry would count them.

### What is not modelled

- Dynamics of the real model: mass, motor torque, caster friction, wheel slip, the body tilting.
- The Kinect camera (the policy uses only the laser and odometry), the bumper (Q-21), the battery, other nodes.
- Moving obstacles, doors, carpets, glass or black surfaces that the laser misses.
- The 0.07 m offset between the turn centre and the laser beyond what the geometry gives: the measured 0.10 to 0.11 m
  drift of the turn centre in the simulator is not reproduced.

### Q-18: where is the footprint?

It is not known whether the 0.18 m disc is centred on the axle or on `base_link`, or whether the body is a disc at all
(spec 008, Q-18). The default here is a disc **centred on the axle** (`footprint.offset_x_m: 0.07`). A disc turning
about its own centre never touches anything while turning in place, so the 2D environment is **optimistic about corners**:
in the real robot, spinning might scrape a wall. A policy that spins in place immediately has an advantage in 2D that it
may not have in the simulator. Calibration (008-R19) and the T807 measurement decide; changing `offset_x_m` in
`robot.yaml` is the only edit needed to test the other option.

## Train, record, look at the runs

```bash
rl/run.sh python scripts/train.py --config configs/ppo_short.yaml          # a short run (150 to 300 k steps)
rl/run.sh python scripts/train.py --config configs/ppo_v1.yaml --seed 2    # the plan's run: 1 M steps, seeds 1 to 3
rl/run.sh python scripts/train.py --config configs/ppo_short_footprint_base_link.yaml   # Q-18, the pessimistic footprint
python3 rl/scripts/list_runs.py                                            # the registry: one line per run
python3 rl/scripts/list_runs.py --show <part of run id>                    # one run: record, validation curve, parity
python3 rl/scripts/list_runs.py --compare <a> <b>                          # side by side, with the config keys that differ
rl/scripts/tensorboard.sh                                                  # http://127.0.0.1:6006, all runs on the same charts
rl/run.sh python scripts/evaluate.py --run <part of run id>                # held-out comparison with EscapeScript (report.md)
rl/run.sh python scripts/export.py --run <part of run id>                  # weights JSON + sha256 + golden.json (train.py already does it)
rl/run.sh python scripts/train_es.py --config configs/es_base_link.yaml --init <ppo run>   # tune the argmax of a PPO actor
rl/run.sh python scripts/action_histogram.py --run <part of run id>        # argmax vs sampled vs random actions on validation seeds
rl/run.sh python scripts/weights_check.py --run <run id> [--tamper]         # what the robot does with a weights file: sha256 check, CHARGED gate
rl/run.sh python scripts/es_step_demo.py [--sigma S]                       # one evolution-strategy generation on a toy, printed step by step
rl/run.sh python scripts/episode_frames.py --run <run id> --seed 20001     # PNGs of one test episode, policy and script, no display needed
rl/run.sh python scripts/train_es.py --config configs/es_demo.yaml --init <ppo run id> --generations 5   # small ES run (30 s), for demos
```

**Every run is recorded** under `rl/runs/<run_id>/` (gitignored, local). `run_id` is `date-time_name_seed_confighash`.

| File | What it holds |
|---|---|
| `record.json` | git sha and number of modified files (`rl/run.sh` passes them in, the container has no git), config hash, package versions, the command line, every seed |
| `configs/` | a copy of the train, env and robot YAML used, and `effective_train_config.json` (with `--seed` or `--total-timesteps` applied) |
| `tensorboard/` | TensorBoard logs: training return, rolling success per class, validation success per class, PPO losses |
| `episodes.csv` | one row per training episode: step, seed, class, return, length, success, contacts, time to success |
| `eval.csv` | validation every N steps: success overall and per class, median time, contacts, `free_after` |
| `checkpoints/` | `best_model.zip` (best validation success), periodic checkpoints, `final_model.zip` |
| `weights.json`, `weights.json.sha256`, `golden.json` | the exported policy of the best checkpoint and its parity vectors (008-R12) |
| `summary.json`, `error.txt` | status, steps, wall time, final and best validation, parity result; the traceback if the run failed |
| `../index.csv` | the registry: `run_id, date, status, config hash, git sha, steps, final success rates, wall time, steps/s` (one line per run, also for failed or interrupted runs) |

The config hash covers `env_v1.yaml`, `robot.yaml` and the train config, so two runs with the same hash used the same numbers.
A reward weight, a randomization range or a robot number cannot change without changing the hash.

## Watching the robot (optional window)

The window is **off unless you ask**: agents, CI and the Docker tests never open one and never import the GUI library.
It draws the 2D world only (walls, legs, the body disc with its heading, the laser rays, the escape phase, step count,
front clearance and episode return). It does **not** show CoppeliaSim; that has its own GUI, started separately with
`SIM_HEADLESS=0 tools/sim.sh start`.

```bash
# replay a saved policy (a weights.json path, or part of a run id), 10 episodes of the test split, capped at 30 fps
RL_GUI=1 rl/run.sh python scripts/evaluate.py --watch <run id> [--episodes 20] [--class leg] [--with-fallback] [--fps 10]
# watch the policy while it trains: one episode of the current policy after every 50 training episodes
RL_GUI=1 rl/run.sh python scripts/train.py --config configs/ppo_short.yaml --render [--render-every 20] [--fps 30]
# the usual comparison tables, with one episode in N shown (runs in one process instead of the worker pool)
RL_GUI=1 rl/run.sh python scripts/evaluate.py --run <run id> --per-class 10 --render --render-every 5
```

`--fps` is the frame-rate cap (10 is real time, since one step is 0.1 s; 0 is uncapped). Close the window or press Esc
to stop watching; training and evaluation carry on without it. In `--render` training the episode that is shown pauses
training while it plays; the numbers are the same as without `--render` (checked by `tests/test_render.py`: same
episodes, validation curve and weights).

In code: `EscapeEnv2D(split, render_mode='human')` opens the window and draws on every `reset` and `step`;
`render_mode='rgb_array'` makes `env.render()` return a `(720, 720, 3)` uint8 array and needs no display.

**In Docker** `RL_GUI=1` adds the X11 socket (`-v /tmp/.X11-unix`), `DISPLAY` and the `XAUTHORITY` file to the container;
it stops with a message if `DISPLAY` is not set. If the window is refused (`could not open the display`), allow local
containers once with `xhost +local:` and run again (`xhost -local:` undoes it). The image carries the X11 client libraries
and `pygame` (`rl/Dockerfile`, `rl/requirements.txt`); the image tag follows those two files, so the first run after they
change rebuilds it. Verified here with a real window from the container on an X11 session; Wayland-only sessions need
XWayland (the default on most desktops).

**On the host** it is simpler: in the training Python (3.12) environment, `pip install -r rl/requirements.txt` (pygame is
there, pinned) and run the same commands without `rl/run.sh`, with `PYTHONPATH=rl:src/vacuum_coverage`, for example
`cd rl && python scripts/evaluate.py --watch <weights.json>`.

If the library or the display is missing, the command stops before any run directory is created, with a message that says
what to install or set. `SDL_VIDEODRIVER=dummy` runs the window code with an invisible window (used by the tests).

## How the comparison is made

`evaluate.py` runs every configuration on the **same episode seeds** (the seed fixes class, layout, wheel lag, noise and
every other random draw), so the comparison is paired. The test seeds (20000 to 20999, 250 per class) are never used in
training; the validation seeds (10000 to 10999) choose the best checkpoint. Configurations: `script_primary` (5 s),
`script_full` (primary + fallback, 16.5 s), `policy` (5 s, loaded through the same `PolicyInference` the robot uses),
`policy_fallback` (what the node runs) and `spin_baseline` (always turn left: a no-learning reference). Success is the node
rule (front clearance at least 0.40 m) for every one of them.

`free_after` (a straight 0.30 m advance at the end pose touches nothing) is almost never true for any agent, because a 0.18 m
disc needs the obstacle at 0.48 m from the axle for a 0.30 m advance while success is declared at 0.40 m from the laser. The
column `ahead m` (median free straight distance at the end pose) shows the same thing continuously. This makes the
`free_after` guard of 008-R23 very weak as specified; see "Open points" in the report.

## Cloud Jobs (spec 009b)

The training and twin Jobs of `deploy/k8s/{training,twin}-job.yaml.tpl` run `scripts/train_job.py` and
`scripts/twin_job.py` in the image built from the repository root (it carries the code, `rl/Dockerfile` does not):

```bash
docker build -f rl/cloud.Dockerfile -t vacuum-cloud-rl:local .      # then k3d image import
```

- Traps (`envs/traps.py`): `base_link` at the origin facing +x; the robot is backed off or pushed into contact along x.
  Traps that cannot be placed or are already front-clear are skipped and counted. The env config keys `traps` and
  `trap_fraction` mix them with synthetic starts; without them nothing changes.
- Budget: `configs/cloud_job.yaml`, or `--timesteps`, `--generations`, `--max-minutes`, `--workers`, `--trap-fraction`
  after the entry point in `scripts/render-job.sh training <run id> python3 /repo/rl/scripts/train_job.py ...`.
- A `RUN_ID` is never overwritten. Besides the files of 009b-R14 the candidate holds `golden.json`, for the parity part
  of 008-R23 (at least 200 rows). `train.json` and `eval.json` list the trap ids used; trap objects above 64 KiB are skipped.
- `eval.json` `pass` is the 008-R23 rule on the held-out traps. Approving a failing candidate is the dashboard's manual
  override.
- Limits: a trap made from one front scan has nothing behind the robot, so reversing is optimistic; the robot is the
  `myrobot` model whatever the trap's profile; the 2D model is not calibrated.
- `S3_ENDPOINT=file:///dir` replaces MinIO with a directory (`<dir>/<bucket>/<key>`) for a local dry run.

## Layout

| Path | What | README |
|---|---|---|
| `Dockerfile`, `requirements.txt`, `requirements.lock.txt`, `run.sh` | the training image and how to run in it | this file |
| `cloud.Dockerfile`, `requirements.cloud.txt`, `cloud.Dockerfile.dockerignore` | image of the cloud Jobs (carries the code) | "Cloud Jobs" above |
| `configs/` | robot, environment, PPO, evolution strategy, Job budget | [configs](configs/README.md) |
| `envs/` | trap starts and the train / held-out split (009b) | [envs](envs/README.md) |
| `escape_rl/` | the 2D environment package | [escape_rl](escape_rl/README.md) |
| `scripts/` | train, evaluate, export, list_runs, tensorboard, Job entry points | [scripts](scripts/README.md) |
| `tests/` | pytest, `rl/run.sh python -m pytest` | [tests](tests/README.md) |
| `runs/` | gitignored: every training run and the registry | |

Related: spec `008-rl-escape`; the robot side that loads the weights is `escape_server` with `strategy: policy`
([`vacuum_coverage`](../src/vacuum_coverage/README.md)); the cloud cycle is `docs/architecture.md` section 4.

## Results (2026-11-30, preliminary: the 2D environment is not calibrated)

Nothing here was checked in CoppeliaSim (008-R19 and R21 are open), so every number is preliminary. Success = front
clearance at least 0.40 m. `script_primary` and `policy` get 5 s; `script_full` and `policy_fallback` (the policy, then the
scripted fallback sweep, which is what the node would run) get 16.5 s. Compare like with like. Test seeds 20000 to 20999,
250 episodes per class, identical episodes for every row. Raw CSVs and
reports stay in `rl/runs/` (local, not committed). PPO training repeated with one config and seed gave identical
validation lines (the 4 that the second, stopped run reached; logs in `rl/runs/logs/determinism_*`).

**008-R23 criterion not met (the `free_after` guard fails; success and parity pass). The policy is kept by owner decision of 2026-11-30 (spec 008-R23 amended); the default strategy stays `scripted`.**

### Current policy: PPO, then an evolution strategy on the argmax

`configs/es_base_link.yaml` (`scripts/train_es.py`): the actor of a PPO run, tuned on the argmax success that the robot
uses (R13 and observation v1 unchanged). Disc on `base_link`, test seeds. The test results of the earlier PPO runs and
variants below had been seen before the strategy was designed; the strategy runs themselves chose their checkpoints on
validation and were evaluated on test once.

The three pipelines, after the three PPO runs of the next section:

| pipeline | strategy seed | starts from PPO seed | generations (kept) | validation success |
|---|---|---|---|---|
| 1 | 1 | 3 | 189 (180) | 95.9% |
| 2 | 2 | 2 | 191 (180) | 96.7% |
| 3 | 3 | 1 | 200 (160) | 97.0% |

```bash
for s in 1 2 3; do rl/run.sh python scripts/train.py --config configs/ppo_v1_footprint_base_link_full_val.yaml --seed $s; done
export RL_CPUS=12 RL_MEMORY=8g
rl/run.sh python scripts/train_es.py --config configs/es_base_link.yaml --generations 189
rl/run.sh python scripts/train_es.py --config configs/es_base_link.yaml --seed 2 --init full_val_s2 --generations 191
rl/run.sh python scripts/train_es.py --config configs/es_base_link.yaml --seed 3 --init full_val_s1 --generations 200
```

The recorded runs stopped on the 45 minute cap of the config, not on a count. `--generations` replaces that cap with the
counts they reached. Such a repeat has not been run, so equality with the recorded weights is expected, not verified
(`--init` also needs exactly one run matching each name).

Mean of the three pipelines; parentheses are the range over them, not a confidence interval. `policy` and
`script_primary` get 5 s, `policy_fallback` and `script_full` 16.5 s.

| config | corner | leg | gap | wall | all |
|---|---|---|---|---|---|
| script_primary | 74.4% | 84.8% | 0.0% | 97.6% | 64.2% |
| policy | 97.3% | 98.4% | 89.7% | 98.8% | **96.1%** (95.4 to 96.5) |
| script_full | 82.8% | 90.0% | 76.4% | 99.2% | 87.1% |
| policy_fallback | 98.8% | 98.7% | 91.3% | 99.9% | **97.2%** (96.0 to 98.1) |

The other measures of 008-R20, per pipeline (times of successful episodes; contact steps are the mean per episode):

| config, pipeline | median s | p90 s | truncated | contact steps | free_after corner / leg / gap / wall / all (%) |
|---|---|---|---|---|---|
| script_primary | 2.4 | 3.7 | 35.8% | 15.3 | 7.6 / 14.0 / 0.0 / 25.2 / 11.7 |
| script_full | 2.5 | 6.0 | 12.9% | 31.0 | 8.8 / 14.0 / 0.0 / 25.6 / 12.1 |
| policy, 1 | 1.8 | 2.8 | 4.6% | 5.2 | 6.8 / 0.0 / 0.0 / 7.2 / 3.5 |
| policy, 2 | 1.9 | 2.4 | 3.5% | 3.0 | 4.8 / 0.0 / 0.0 / 3.6 / 2.1 |
| policy, 3 | 1.8 | 2.4 | 3.7% | 2.8 | 10.8 / 0.0 / 0.0 / 8.8 / 4.9 |
| policy_fallback, 1 | 1.8 | 2.8 | 4.0% | 9.8 | 7.2 / 0.0 / 0.0 / 7.6 / 3.7 |
| policy_fallback, 2 | 1.9 | 2.4 | 1.9% | 5.2 | 5.2 / 0.0 / 0.0 / 3.6 / 2.2 |
| policy_fallback, 3 | 1.8 | 2.4 | 2.6% | 5.7 | 11.2 / 0.0 / 0.0 / 8.8 / 5.0 |

Paired with `script_full`, same 1000 episodes: only `policy_fallback` succeeds in 93 to 112, only `script_full` in 2 to 4.
Pipeline 3, the best on validation (test 96.3%, with fallback 97.4%), also reaches 98.6% (100% with fallback) with the
disc on the axle, where `script_full` has 99.9% and always turning left 99.2%.

Default footprint (disc on the axle), `configs/ppo_v1.yaml`, PPO seeds 1 to 3, no strategy tuning: policy 98.2 to 99.4%,
with fallback 100%, `script_primary` 71.0%, `script_full` 99.9%, always turning left 99.2%. Not evidence of learning.

### PPO alone, disc on `base_link` (Q-18 pessimistic)

`configs/ppo_v1_footprint_base_link_full_val.yaml`, 1 M steps, seeds 1 to 3, best checkpoint on all 1000 validation seeds.

| config | corner | leg | gap | wall | all (95% CI) | median s | p90 s | free_after |
|---|---|---|---|---|---|---|---|---|
| script_primary | 74.4% | 84.8% | 0.0% | 97.6% | 64.2% (61.2 to 67.1) | 2.4 | 3.7 | 11.7% |
| script_full | 82.8% | 90.0% | 76.4% | 99.2% | **87.1%** (84.9 to 89.0) | 2.5 | 6.0 | 12.1% |
| spin only | 3.2% | 23.2% | 35.2% | 0.0% | 15.4% (13.3 to 17.8) | 0.9 | 2.4 | 0.2% |
| policy, seed 1 | 97.6% | 41.2% | 68.8% | 98.0% | 76.4% (73.7 to 78.9) | 1.8 | 2.4 | 4.9% |
| policy, seed 2 | 97.2% | 42.4% | 61.6% | 98.4% | 74.9% (72.1 to 77.5) | 1.9 | 2.4 | 2.8% |
| policy, seed 3 | 96.8% | 72.0% | 68.4% | 97.6% | 83.7% (81.3 to 85.9) | 1.9 | 2.4 | 3.9% |
| policy_fallback, seed 1 | 99.2% | 41.2% | 70.0% | 99.2% | **77.4%** (74.7 to 79.9) | 1.8 | 2.4 | 5.0% |
| policy_fallback, seed 2 | 99.2% | 42.4% | 64.4% | 99.6% | **76.4%** (73.7 to 78.9) | 1.9 | 2.4 | 2.9% |
| policy_fallback, seed 3 | 99.2% | 72.0% | 70.4% | 98.8% | **85.1%** (82.8 to 87.2) | 1.9 | 2.4 | 4.1% |

Paired on the same seeds, `policy_fallback` against `script_full`:

| seed | both ok | only policy_fallback | only script_full | neither |
|---|---|---|---|---|
| 1 | 708 | 66 | 163 | 63 |
| 2 | 696 | 68 | 175 | 61 |
| 3 | 769 | 82 | 102 | 47 |

The policy phase alone beats the primary phase (74.9 to 83.7 % against 64.2 %), mostly on gaps and corners, and is faster
when it succeeds. Legs are where it loses.

Why `free_after` is lower for the policy: it stops as soon as the front reads 0.40 m, usually by turning in place, while
the script has backed away first.

### Diagnosis: the policy learned the escapes, the argmax loses them

Validation seeds, seed 1 of the runs above, policy phase of 5 s, from `scripts/action_histogram.py`:

| actions | corner | leg | gap | wall | all |
|---|---|---|---|---|---|
| argmax of the logits (what the robot does, R13) | 96.8% | 47.6% | 74.0% | 97.2% | 78.9% |
| sampled from the same logits | 96.4% | 99.6% | 95.6% | 98.0% | 97.4% |
| uniform random (control) | 2.8% | 20.0% | 20.4% | 2.0% | 11.3% |
| argmax, then the scripted fallback | 97.6% | 48.8% | 74.0% | 98.8% | 79.8% |
| sampled, then the scripted fallback | 97.6% | 100% | 97.2% | 99.2% | 98.5% |
| random, then the scripted fallback | 18.0% | 81.6% | 53.6% | 38.8% | 48.0% |

A refused move leaves the observation almost unchanged, so the argmax picks the same action again until the episode ends:
failed leg episodes consist almost only of left and right turns into the obstacle. On legs, even random actions followed by
the fallback (81.6 %) do better than the argmax policy followed by the fallback (48.8 %).

The sampled rows are a diagnosis, not deployable (R13 is deterministic). The evolution strategy above removes the lock.

### What else was tried (base_link footprint, one seed each, test seeds, 200-episode selection)

No saved artifact: these runs and their reports were lost in a machine shutdown, and the rows are transcribed from the
output of that evaluation.

| change (config) | corner | leg | gap | wall | policy | policy_fallback |
|---|---|---|---|---|---|---|
| contact penalty -0.01 (`ppo_v1_footprint_base_link_light_contact.yaml`) | 96.0% | 32.8% | 48.0% | 98.4% | 68.8% | 69.8% |
| entropy coefficient 0.03 (`..._ent03.yaml`) | 96.4% | 46.0% | 54.8% | 97.6% | 73.7% | 75.6% |
| time -0.002 and contact -0.01 (`..._weak_time.yaml`) | 96.8% | 56.0% | 60.4% | 98.4% | 77.9% | 81.6% |

None of these beats the range of the base seeds (74.9 to 83.7 %), so none is shown to help.

### Trying to make the policy deterministic (one seed each, 2 M steps, validation seeds)

| entropy coefficient | policy entropy at the end (nats; uniform is 2.08) | argmax leg / gap | sampled leg / gap | mean top-1 probability, leg / gap |
|---|---|---|---|---|
| constant 0.01 (1 M steps, the base run) | 1.01 | 48% / 74% | 100% / 96% | 0.58 / 0.51 |
| 0.01 to -0.01 linearly (`..._anneal.yaml`) | 0.55 | 55% / 52% | 99% / 96% | 0.61 / 0.57 |
| 0.01 to -0.03 by 40 % of the run, then held (`..._anneal_hold.yaml`) | 0.20 | 33% / 48% | 99% / 94% | 0.67 / 0.66 |

The first schedule never made the policy near-deterministic. The stronger one did on corners and walls (mean top-1
probability 0.99) but not on legs and gaps (about 0.67): the policy kept its randomness exactly in the aliased states,
and the argmax got no better. The evolution strategy above later found a deterministic policy over observation v1, so the limit was PPO's sampled
objective, not the observation.

### Open points

- Q-18 (where the footprint is) decides which of the two cases is the robot. Only the simulator can settle it.
- Calibration of the 2D model (008-R19) and the validation in CoppeliaSim (008-R21) are not done.
- `free_after` is about 0 for every agent on the axle footprint and low on the other, so the R23 guard cannot separate good
  from bad escapes as written. The architect should decide whether the threshold (0.40 m at the laser) or the advance
  (0.30 m) should change; this README does not substitute another criterion.
- `EscapeScript` has no public `start_fallback`; `escape_rl/agents.py` calls the private `_start_fallback`.
- `escape_rl/agents.py` hands over to the fallback sweep with the public `EscapeScript.begin_fallback`, as the robot does.
- The success numbers use the 2D contact rule "refuse the move" with no sliding; 008-R19 c may change it.
