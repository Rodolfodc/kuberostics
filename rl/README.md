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

## Layout

```
Dockerfile, requirements.txt, requirements.lock.txt, run.sh   the training image and how to run in it
configs/robot.yaml                                            the robot (this file's section above)
escape_rl/                                                    the 2D environment (importable package; render.py and viewer.py are the optional window)
scripts/                                                      train, evaluate, export, list_runs, tensorboard
tests/                                                        pytest, run with rl/run.sh python -m pytest
runs/                                                         gitignored: every training run and the registry
```

## Results so far (2026-11-29, preliminary)

Two short runs (150 k steps, one seed each, about 4.5 min on 4 CPUs, 550 env steps/s with 4 workers) plus a 20 k step pipeline
smoke test (`smoke`, in the registry). Test seeds 20000 to 20999, 250 episodes per class, identical episodes for every row.
Raw CSVs and reports stay in `rl/runs/` (local). Success = front clearance at least 0.40 m within 5 s (policy, script primary) or 16.5 s (full).

**A. Footprint disc on the axle centre (the Q-18 default), run `ppo_short_s1_465f3a`**

| config | corner | leg | gap | wall | all (95% CI) | median s | p90 s |
|---|---|---|---|---|---|---|---|
| script_primary | 97.6% | 87.6% | 0.0% | 98.8% | 71.0% (68.1 to 73.7) | 1.6 | 1.8 |
| script_full | 100% | 99.6% | 100% | 100% | 99.9% | 1.7 | 11.8 |
| spin only (always turn left) | 96.8% | 100% | 100% | 100% | 99.2% | 1.9 | 3.9 |
| policy | 97.6% | 100% | 100% | 100% | 99.4% (98.7 to 99.7) | 1.8 | 3.6 |
| policy + fallback | 100% | 100% | 100% | 100% | 100% | 1.8 | 3.7 |

The policy beats the script's primary phase here, but a plain spin does as well: it learned to turn in place, which in this
model never touches anything. The R23 rule prints PASS, and that PASS is not evidence. The policy was already at 100 % validation at 30 k steps.

**B. Same policy A evaluated with the disc centred on `base_link` (cross-check, not trained for it)**: policy 14.1 %, spin 15.4 %,
`script_primary` 64.2 %, `script_full` 87.1 %. A spinning policy breaks as soon as turning can scrape.

**C. Trained and evaluated with the disc on `base_link` (Q-18 pessimistic), run `ppo_short_fp_base_link_s1_1a0439`**

| config | corner | leg | gap | wall | all (95% CI) | median s | p90 s | free_after |
|---|---|---|---|---|---|---|---|---|
| script_primary | 74.4% | 84.8% | 0.0% | 97.6% | 64.2% (61.2 to 67.1) | 2.4 | 3.7 | 11.7% |
| script_full | 82.8% | 90.0% | 76.4% | 99.2% | 87.1% (84.9 to 89.0) | 2.5 | 6.0 | 12.1% |
| spin only | 3.2% | 23.2% | 35.2% | 0.0% | 15.4% | 0.9 | 2.4 | 0.2% |
| policy | 96.4% | 29.6% | 47.6% | 98.4% | 68.0% (65.0 to 70.8) | 1.8 | 2.5 | 2.4% |
| policy + fallback | 97.2% | 29.6% | 48.8% | 99.2% | 68.7% | 1.8 | 2.6 | 2.4% |

Paired against `script_primary`: both succeed 492, only policy 188, only script 150, neither 170. The policy is slightly ahead
of the primary phase on success (the intervals touch), better on corners and gaps, much worse on legs, and its `free_after`
(2.4 %) is below the script's (11.7 %), so the **R23 rule fails** here. It is far below `script_full` (87 %), and the
"policy + fallback" row is almost the same as the policy alone, so the node's fallback adds almost nothing (its sweep needs
a turn that scrapes). The run was still improving on corners at 150 k steps; legs were stuck near 34 % on validation.

**Plain reading for the go/no-go (2026-12-01).** Nothing here shows the learned policy is better than the scripted escape. With
the optimistic footprint it ties a no-learning spin. With the pessimistic footprint it ties the script's primary phase after
150 k steps, is worse on `free_after`, and is far below the full scripted escape. One seed and 150 k steps are not the plan's
3 seeds x 1 M steps, so this is preliminary, and the answer depends on Q-18, which only the simulator can settle (T807).
The scripted escape stays the fallback.

**Open points.**
- `free_after` is about 0 for every agent on the axle footprint and low on the other (see above), so the R23 guard cannot
  separate good from bad escapes as written. The architect should decide whether the threshold (0.40 m at the laser) or the
  advance (0.30 m) should change; this README does not substitute another criterion.
- `EscapeScript` has no public `start_fallback`; `escape_rl/agents.py` calls the private `_start_fallback` (marked TODO for ros-dev).
- The `free_after` and success numbers use the 2D contact rule "refuse the move" with no sliding; 008-R19 c may change it.
