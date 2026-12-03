# The learned escape policy, explained

For the live presentation. It describes what the code on `main` does (commit `e9eb95d`), not what the specs wished for.
Companion file: [`rl-live-edits.md`](rl-live-edits.md), a cookbook of edits that were all run and timed.
Paths are relative to the repository root; `file:function` points to where each step lives.

Short version, in five sentences:

1. When the vacuum is stuck (corner, chair leg, narrow gap, wall), a small neural network can pick the next move instead of
   the scripted reverse-and-turn routine.
2. It is trained in a fast 2D simulation (no CoppeliaSim): first **PPO** from Stable-Baselines3, then an **evolution
   strategy (ES)** that fine-tunes the PPO actor on the success rate of its *argmax* action.
3. It is judged against the scripted escape on the same 2D episodes, on seeds never used for training.
4. The weights are exported as a JSON file bound to a sha256, approved by a human, and loaded by the robot only in mode
   CHARGED; any failure falls back to the scripted sweep.
5. Result (preliminary, 2D only, never checked in CoppeliaSim): it escapes more often than the scripted primary phase but
   fails the `free_after` guard of 008-R23, so the default strategy stays `scripted` and the policy is kept by owner decision.

## 1. The big picture

![Overview of the RL escape pipeline](../diagrams/render/rl-overview.svg)

Source: `docs/diagrams/rl-overview.mmd`.

| Stage | Where | Runs on | Notes |
|---|---|---|---|
| Train (PPO then ES) | `rl/scripts/train.py`, `rl/scripts/train_es.py` | Docker image `rl/Dockerfile`, CPU only, Python 3.12 | No simulator; torch and SB3 never reach the robot (Q-05, 008-R22) |
| Evaluate | `rl/scripts/evaluate.py` | same image | Policy and `EscapeScript` on identical seeds |
| Export | `rl/escape_rl/export.py` | same image | `weights.json`, `weights.json.sha256`, `golden.json` |
| Cloud: twin and approval | `rl/scripts/twin_job.py`, `deploy/cloud/approval/` | local k3d cluster | Code on `main`; **no end-to-end run recorded** (`docs/architecture.md`, T937 is open) |
| Load on the robot | `src/vacuum_coverage/.../policy_loader.py`, `escape_server_node.py` | ROS node, numpy only | `strategy` default is `scripted` |

Why 2D and not CoppeliaSim (decision D-29, `specs/008-rl-escape/spec.md`): with the 452-beam laser one laser sweep costs
about 0.22 s of wall time in the simulator, so a laser robot reaches about 4 steps/s at best. The 319 steps/s measured
in D-11 was for a robot with no laser and no Kinect. PPO needs hundreds of thousands of steps. In 2D the same task runs at
about 500 steps/s per training run on this machine (measured, see the cookbook).

## 2. Notebook RL versus this project

If you know the standard notebook recipe (CartPole, `model.learn`, plot the return), most pieces are the same; the
differences are in what is evaluated and how the result is shipped.

| Notebook habit | Here | Where |
|---|---|---|
| `env = gym.make("CartPole-v1")` | Own Gymnasium env `EscapeEnv2D`, 43 floats in, 8 discrete actions | `rl/escape_rl/env2d.py:EscapeEnv2D` |
| `env.reset()` gives a random start | `reset(options={'episode_seed': s})`: the seed fixes the class, layout, wheel lag, laser noise, odometry error. Same seed gives the same episode | `env2d.py:reset` (line 140) |
| `env.step(a)` | One step is 0.1 s of simulated time, 10 sub-steps of 0.01 s; a move into an obstacle is refused | `env2d.py:_advance` (line 207) |
| Reward from the env, one number | Time, contact, potential shaping, success, truncation (all weights in a YAML file) | `rl/configs/env_v1.yaml`, lines 24 to 28 |
| Policy network `nn.Sequential` | SB3 `MlpPolicy`: actor 43-64-64-8 with tanh, separate critic 64-64 | `rl/scripts/train.py:main`, `PPO('MlpPolicy', ...)` (line 246) |
| Optimizer `Adam(lr=3e-4)` in a hand-written loop | PPO inside SB3 (Adam inside), then ES with its own Adam on the weight vector | `train.py`, `rl/escape_rl/es.py:EvolutionStrategy` |
| Rollout buffer | 4 parallel envs (`SubprocVecEnv`) times 512 steps = 2048 steps per update | `train.py:make_env_fn`, config `n_envs`, `n_steps` |
| Evaluate with the training env, mean return | Held-out **validation** seeds for choosing a checkpoint, **test** seeds for the report; the metric is success rate, not return; argmax action, not sampled | `train.py:ValidationEval`, `rl/scripts/evaluate.py` |
| `model.save("ppo.zip")` | `checkpoints/best_model.zip` (best validation), then export to `weights.json` + sha256 sidecar + `golden.json` | `train.py`, `rl/escape_rl/export.py:export_weights` |
| Deploy: `model.predict` in the same notebook | The robot has no torch: a numpy class re-implements the forward pass and is checked against SB3 on 300 stored rows | `src/vacuum_coverage/vacuum_coverage/core/escape_policy.py:PolicyInference`, `export.py:parity` |
| (nothing) | Baseline: the scripted `EscapeScript`, run through the same env and the same success test | `rl/escape_rl/agents.py:run_script` |
| (nothing) | Approval, sha256 binding, load only in CHARGED, fallback | section 6 |

Two things that surprise people coming from notebooks:

- **The reward is only used by PPO.** The ES stage ignores it completely (its fitness is described in section 4). Editing
  a reward weight and then running only ES changes nothing. Also, reward is not the evaluation metric.
- **Every run is recorded** under `rl/runs/<run_id>/` (gitignored): config copies and hash, git sha, seeds, package
  versions, CSVs, TensorBoard logs, the registry `rl/runs/index.csv`. See `rl/README.md`.

## 3. The environment

### 3.1 What one episode looks like

![One episode of EscapeEnv2D](../diagrams/render/rl-episode.svg)

Source: `docs/diagrams/rl-episode.mmd`.

The task: the robot starts **touching an obstacle** (clearance 0 to 0.01 m). It has at most 5 s (50 steps) to turn or move
until the **front sector** (beams within +-0.35 rad of straight ahead) reads at least **0.40 m**. That success test is
the rule `escape_server` uses on the real robot (`scan_utils.sector_min`), for the policy and for the script. The environment
uses a faster numpy equivalent of the call, and a test compares the two (`env2d.py:front_clearance`).

Four start classes, each 25 % of the episodes (`seed mod 4`), built from primitives (`rl/escape_rl/scenarios.py`):

| Class | Layout | What makes it hard |
|---|---|---|
| corner | two perpendicular walls, robot facing in | Must back out and turn |
| leg | 1 to 4 round legs (radius 0.015 to 0.04 m), robot touching one | Turning into the leg can scrape (with the `base_link` footprint); the class where PPO alone lost most |
| gap | doorway 0.36 to 0.42 m wide, robot wedged in it | Scripted primary phase succeeds 0 % here |
| wall | one wall, oblique heading up to 70 degrees | Easy: turn away |

Each class adds 0 to 3 distractor obstacles. Wheel lag, wheel gains, laser noise, dropped beams, scan delay (0 or 1 step) and
odometry error are drawn per episode, so the policy cannot rely on one exact robot (ranges in `env_v1.yaml`,
`randomization:`).

### 3.2 Observation (43 numbers in [0, 1])

Built by `ObservationBuilder.build` in `src/vacuum_coverage/vacuum_coverage/core/escape_policy.py` (line 111). The *same
class* runs in training and on the robot (decision D-31), so training and runtime cannot disagree about the input.

| Indices | Count | Content |
|---|---|---|
| 0 to 29 | 30 | Laser sectors (about 15 beams each): minimum valid range, capped at 2.0 m, divided by 2.0. A miss (`inf`) counts as free |
| 30 to 37 | 8 | Previous action, one-hot (all zero at the first step) |
| 38 | 1 | Elapsed time of the policy phase divided by 5 s |
| 39 to 42 | 4 | Odometry since the start in the start frame: dx and dy over +-0.5 m, then (sin dyaw + 1)/2 and (cos dyaw + 1)/2 |

The laser covers -90 to +90.4 degrees only: **the robot is blind behind it** (reversing is a gamble, Q-21).

### 3.3 Actions (8 discrete, held for 0.1 s)

Speeds are the ones the script uses (0.15 m/s, 1.0 rad/s) so the comparison is fair.

| Index | Action | (v m/s, w rad/s) |
|---|---|---|
| 0 | forward | (+0.15, 0) |
| 1 | reverse | (-0.15, 0) |
| 2 | left | (0, +1.0) |
| 3 | right | (0, -1.0) |
| 4 | forward-left | (+0.15, +0.5) |
| 5 | forward-right | (+0.15, -0.5) |
| 6 | reverse-left | (-0.15, +0.5) |
| 7 | reverse-right | (-0.15, -0.5) |

### 3.4 Reward (PPO stage only), `rl/configs/env_v1.yaml:reward`, code at `env2d.py` lines 234 to 245

| Term | Weight | When | Intent (from the spec and code comments) |
|---|---|---|---|
| time | -0.01 | every step | Escape quickly |
| contact | -0.1 | each step in which a sub-step move was refused | Do not push against the obstacle |
| shaping | gamma (0.99) * Phi(s') - Phi(s), with Phi = min(front clearance, 2.0 m) / 2.0 | every step | Dense hint "open the front". Potential-based, so by the standard result it does not change which policy is optimal |
| success | +10 | the step on which the front reaches 0.40 m (episode ends) | Terminal goal |
| truncation | -5 | step 50 reached without success | Failing costs more than the time spent |

The weights are *initial values the owner may tune*; a change gives a new config hash in the run record.
A trap for the live demo: the unit test `tests/test_env2d.py::test_reward_terms_on_a_hand_case` hard-codes -0.1 and fails
if you change the contact weight (the cookbook shows this).

### 3.5 Termination

- **Terminated (success):** front clearance at least 0.40 m.
- **Truncated:** 50 steps (5.0 s) without success. Evaluation of the full node behaviour runs 165 steps (5 s policy + 11.5 s
  fallback sweep).
- Contact never ends the episode.

### 3.6 Physics in 2D, in one paragraph

Differential drive about the axle centre, wheel speeds follow a first-order lag, speed caps 0.5 m/s and 90 degrees/s, a
452-ray laser cast with numpy from `base_link` (0.07 m behind the axle). Body: a disc of radius 0.18 m. Two footprint
placements exist (Q-18, unresolved): centred on the axle (turning in place never touches anything, **optimistic**) or on
`base_link` (spinning can scrape, **informative**, used for all headline results below). No sliding along walls, no bounce.
Details and the list of what is not modelled: `rl/README.md`.

## 4. The training algorithm, step by step

![Two-stage training](../diagrams/render/rl-training-loop.svg)

Source: `docs/diagrams/rl-training-loop.mmd`.

The pipeline is **PPO, then ES**. Why two stages (`rl/README.md`, "Diagnosis"): PPO trains a policy that *samples* its
action, but the robot runs the *argmax* (008-R13, deterministic). After PPO the argmax kept choosing the same refused move
(for example turning into a chair leg) because a refused move leaves the observation almost unchanged. Sampling the same
logits escaped 99.6 % of leg episodes; the argmax only 47.6 %. ES scores exactly what the robot runs, so it removes that gap.

### 4.1 Stage 1: PPO (Stable-Baselines3)

| Step | What happens | Where |
|---|---|---|
| 1 | 4 envs run 512 steps each with the current stochastic policy: a rollout of 2048 transitions | `train.py:main`, `n_envs: 4`, `n_steps: 512` |
| 2 | Advantages by GAE (gamma 0.99, lambda 0.95) | SB3 |
| 3 | 10 epochs over the rollout in minibatches of 256, clipped surrogate loss, entropy bonus `ent_coef` 0.01 (encourages randomness), Adam lr 3e-4 | SB3, config `ppo:` |
| 4 | Every N steps (50000 in the full config, 30000 in the short one) run the validation seeds with the **argmax** action, keep `best_model.zip` by success rate (tie: lower median time) | `train.py:ValidationEval` (line 80) |
| 5 | At the end, export the best actor and check parity | `train.py` after `model.learn` |

Network: actor `Linear(43,64)-tanh-Linear(64,64)-tanh-Linear(64,8)` = 7,496 weights; critic is separate and not exported.

### 4.2 Stage 2: evolution strategy on the argmax success

`rl/escape_rl/es.py:EvolutionStrategy`, driven by `rl/scripts/train_es.py`. It starts from `best_model.zip` of a PPO run
(`--init`) and treats the 7,496 actor weights as one vector theta. **It uses no reward and no gradient of the policy.**

| Step | What happens | Where |
|---|---|---|
| 1 ask | Draw `pairs` noise vectors e (standard normal). Candidates: `theta + sigma*e` for all, then `theta - sigma*e` for all (antithetic) | `es.py:ask` (line 60) |
| 2 fitness | Each candidate plays the same set of train episodes with argmax actions. Score per episode: 0 on failure, `1 + time_bonus * (1 - t/5 s)` on success. Candidate fitness is the mean | `train_es.py:_score` (line 55) |
| 3 rank | Replace scores by centred ranks in [-0.5, 0.5] (only the order matters; equal scores share a rank) | `es.py:centred_ranks` (line 40) |
| 4 gradient | `g = sum_i (rank(+e_i) - rank(-e_i)) * e_i / (pairs * sigma)` | `es.py:tell` (line 65) |
| 5 update | Adam step on theta (lr 0.01) with weight decay 0.005 | `es.py:tell` |
| 6 validate | Every `every_generations`: validation seeds, argmax; keep the best theta as `best_model.zip` and export it | `train_es.py:validation_result`, `save_best` |

Class weights during ES training are corner 1, leg 3, gap 3, wall 1 (hard classes get more episodes); validation keeps 25 %
each. Defaults of the recorded runs: `pairs 32` (64 candidates), `sigma 0.05`, 100 episodes per candidate, 12 workers,
up to 45 minutes (`configs/es_base_link.yaml`).

### 4.3 A worked numeric example (run, not hand-computed)

`rl/scripts/es_step_demo.py` runs one generation of the same `EvolutionStrategy` class on a toy: 3 weights, fitness =
minus squared distance to the target (1, -1, 0.5), `pairs = 2`, `sigma = 0.1`, `lr = 0.1`, seed 0:

| Quantity | Value |
|---|---|
| theta | (0, 0, 0) |
| noise e1, e2 | (0.126, -0.132, 0.640), (0.105, -0.536, 0.362) |
| 4 candidates | (+e1 s), (+e2 s), (-e1 s), (-e2 s) with s = 0.1, e.g. +e1: (0.013, -0.013, 0.064) |
| fitness | -2.139, -2.090, -2.370, -2.419 |
| centred ranks | 0.167, 0.5, -0.167, -0.5 |
| rank(+e) - rank(-e) per pair | 0.333, 1.0 |
| gradient estimate | (0.734, -2.899, 2.875) |
| theta after the Adam step | (0.1, -0.1, 0.1): distance to the target 1.500 to 1.334 |

Read it as: the "+e" candidates beat their mirror images, so the update moves theta along e, weighted by how much better
the pair did. Note that the first Adam step moves every weight by exactly `lr`: with `--sigma 1.0` the fitness changes
and the gradient estimate is ten times smaller, but the ranks and the step are identical. In the real run theta has 7,496
entries and the fitness is noisy, which is why many generations and a validation check are needed.

## 5. Evaluation against the scripted escape

How the comparison is made (`rl/scripts/evaluate.py`, `rl/README.md` "How the comparison is made"):

| Item | Value |
|---|---|
| Seed ranges | train 0 to 9999, validation 10000 to 10999 (chooses checkpoints), **test 20000 to 20999** (reporting), 250 per class |
| Paired | Every configuration plays the **same episode seeds** (the seed fixes class, layout, lag, noise) |
| Success | front clearance at least 0.40 m, the node rule, for every agent |
| `script_primary` | `EscapeScript` for 5 s |
| `script_full` | script primary + fallback sweep, 16.5 s |
| `policy` | the exported weights through `PolicyInference` (the code the robot runs), 5 s |
| `policy_fallback` | policy 5 s, then the scripted fallback sweep: what the node runs |
| `spin_baseline` | always turn left: a no-learning reference |
| Metrics (008-R20) | success rate with Wilson 95 % CI, median and p90 time to success, truncation rate, contact steps, `free_after` |
| `free_after` | a straight 0.30 m advance from the end pose touches nothing (it stays high only if the robot ends facing open space) |

### Results recorded in `rl/README.md` (2026-11-30, preliminary, 2D only)

Disc on `base_link`, test seeds, 250 episodes per class, mean of three PPO-then-ES pipelines (range in parentheses).

| Config | corner | leg | gap | wall | all |
|---|---|---|---|---|---|
| script_primary (5 s) | 74.4 % | 84.8 % | 0.0 % | 97.6 % | 64.2 % |
| policy (5 s) | 97.3 % | 98.4 % | 89.7 % | 98.8 % | **96.1 %** (95.4 to 96.5) |
| script_full (16.5 s) | 82.8 % | 90.0 % | 76.4 % | 99.2 % | 87.1 % |
| policy_fallback (16.5 s) | 98.8 % | 98.7 % | 91.3 % | 99.9 % | **97.2 %** (96.0 to 98.1) |

Other measures (008-R20):

| Config | median s | p90 s | truncated | contact steps | free_after (all) |
|---|---|---|---|---|---|
| script_primary | 2.4 | 3.7 | 35.8 % | 15.3 | 11.7 % |
| script_full | 2.5 | 6.0 | 12.9 % | 31.0 | 12.1 % |
| policy, three pipelines | 1.8 to 1.9 | 2.4 to 2.8 | 3.5 to 4.6 % | 2.8 to 5.2 | 2.1 to 4.9 % |
| policy_fallback, three pipelines | 1.8 to 1.9 | 2.4 to 2.8 | 1.9 to 4.0 % | 5.2 to 9.8 | 2.2 to 5.0 % |

PPO alone (before ES), same footprint, 1 M steps, seeds 1 to 3:

| Config | all |
|---|---|
| policy | 74.9 % to 83.7 % (below script_full, 87.1 %) |
| policy_fallback | 76.4 % to 85.1 % |

With the disc centred on the axle (optimistic footprint) the scripted full sequence reaches 99.9 % and always turning left
99.2 %, so those numbers are **not evidence of learning**.

### Honest reading

| Claim | Status |
|---|---|
| The policy escapes more often than the scripted primary phase in 2D (96.1 % vs 64.2 %, and 97.2 % vs 87.1 % with fallback) | True, preliminary, 2D, `base_link` footprint |
| The policy is faster and touches less | True in those runs (median 1.8 s vs 2.4 s; 3 to 5 contact steps vs 15) |
| The policy ends in a *better pose* | **False**: `free_after` is 2 to 5 % against 11.7 % for the script. It stops as soon as the front reads 0.40 m, usually by turning in place, still facing the trap. This is why **008-R23 is "not met"** |
| It works on the real robot / in CoppeliaSim | **Not known.** 008-R19 (calibration) and 008-R21 (validation) were never run |
| PPO alone is good enough | **No**: 74.9 to 83.7 % on `base_link`; the argmax locks (section 4) |
| It is the default | **No.** `strategy` stays `scripted`; the policy is kept by owner decision of 2026-11-30 (008-R23 amended) |

## 6. Export and safe deployment

![Approval, loading and fallback](../diagrams/render/rl-deploy-gate.svg)

Source: `docs/diagrams/rl-deploy-gate.mmd`.

### 6.1 Files

| File | Content | Written by |
|---|---|---|
| `weights.json` | format `vacuum-escape-policy/1`, obs/action versions, the three layers (`W` rows, `b`, activation), `range_cap_m`, run id, git sha, config hash | `export.py:export_weights` (line 59) |
| `weights.json.sha256` | `<hex>  weights.json` | `export.py:write_with_sidecar` (line 50) |
| `golden.json` | 300 observations (every second episode uses random actions) with the SB3 logits and argmax | `export.py:write_golden` (line 85) |

Parity check (`export.py:parity`, line 96): reload with `PolicyInference`, require max logit error at most 1e-4 and the
same argmax on every row whose top-2 margin is at least 1e-4. In the demo runs the error was about 4e-7 on 300 of 300 rows.
The cloud Job refuses a candidate with fewer than 200 golden rows (`escape_rl/cloud.py:require_golden_rows`).

### 6.2 The chain of trust

| Step | Check | Where |
|---|---|---|
| Candidate upload | Weights go last, so their presence means a complete candidate; a `RUN_ID` is never overwritten | `escape_rl/cloud.py:upload_candidate` |
| Twin evaluation | 2D evaluation on **held-out traps** (sha256 split, never trained on); `pass` is the 008-R23 rule: success and `free_after` not below the script's primary phase, parity ok | `escape_rl/cloud.py:verdict` (line 153), `rl/scripts/twin_job.py` |
| Approval | Only a candidate with `"pass": true` **and** an `eval.json` whose sha256 equals the weights' sha256. A failing one needs an explicit override with a written reason; it is logged as WARN and recorded next to the approved object | `deploy/cloud/approval/approval_core.py:approve` (line 173) |
| Approval form token | HMAC over action, run id and the digests of weights and `eval.json`, starting with a random **nonce**; single use, expires after 15 minutes. A forged or replayed POST is refused | `deploy/cloud/approval/web.py` |
| Publication order | Sidecar first, then weights, so new weights never appear with an old sidecar | `approval_core.py:_publish` (line 167) |
| Robot download | `cloud_sync` fetches with a conditional request and writes the file atomically at `policy_path`, only in CHARGED | `src/vacuum_cloud_sync`, D-32 |
| Robot load | `PolicyInference.load` recomputes the file sha256 and compares it with the sidecar; checks format, versions, shapes, finite values, range cap | `escape_policy.py:load` (line 183) |
| CHARGED gate | Only when the last mode is `CHARGED` and no goal is running; read at the mode change and every `policy_check_period_s` (10 s); reload only if the sha256 changed; a rejected file keeps the weights already loaded | `escape_policy.py:LoadGate.decide` (line 292), `policy_loader.py:PolicyHolder.poll` (line 68) |
| Runtime | Policy runs for the 5 s primary budget; on success `strategy` is `rl`. If the budget ends, there is no scan, the observation or policy raises, or a logit is not finite: the **scripted fallback sweep** runs on the same step | `policy_session.py:_auto_step` (line 94), `_abandon` (line 129) |
| No valid weights | `strategy: policy` with no loaded file runs the scripted escape, WARN once per goal | `escape_server_node.py` |

Why CHARGED: Art. VII.3 says new weights load only while docked, so the robot never changes behaviour in the middle of
cleaning. Why sha256: it binds an evaluation to bytes. It is an **integrity** check, not authentication; anyone who can
write both files can write a matching sidecar (the approval step is the control).

Live proof of the load gate and of tampering: cookbook edit 7 (`rl/scripts/weights_check.py`).

## 7. Glossary

| Term | Meaning here |
|---|---|
| Episode | One stuck situation from start until success or the 5 s limit |
| Policy | The network mapping the 43 numbers to one of 8 actions |
| Argmax policy | Always take the highest-scoring action; what the robot does. PPO optimises a *sampling* policy instead |
| PPO | Proximal Policy Optimization: actor-critic, many gradient steps per rollout, loss clipped so the policy changes slowly |
| GAE | Generalised advantage estimation: a smoothed estimate of how much better an action was than average |
| Entropy coefficient | Bonus for randomness in PPO's loss; high value, more exploration |
| ES | Evolution strategy: perturb the weights, keep what scores better; no backpropagation |
| Antithetic sampling | Evaluate `theta + sigma e` and `theta - sigma e`, which cuts the variance of the gradient estimate |
| Centred ranks | Scores replaced by their order in [-0.5, 0.5]; robust to outliers and to the scale of the fitness |
| Adam | Optimizer with per-weight step sizes; its first step is +-lr per weight |
| Potential-based shaping | Extra reward `gamma Phi(s') - Phi(s)`; adds guidance without changing the optimal policy |
| Train / validation / test split | Seeds 0 to 9999 / 10000 to 10999 / 20000 to 20999; validation picks the checkpoint, test is reported |
| `free_after` | After the episode, a straight 0.30 m advance is collision-free: a proxy for "left the trap and faces open space" |
| Golden vectors | Stored observations with the reference logits, used to prove the numpy export equals SB3 |
| Sidecar | The `.sha256` file next to the weights |
| Fallback sweep | The deterministic part of the scripted escape (005-R11) that always runs after the policy phase |
| CHARGED | A mode of the IA368II behaviour server (docked and charged); the only mode in which weights load |
| Twin | The 2D environment run as a cloud Job on held-out traps to decide pass or fail |
| Trap | A stuck situation recorded from a real stuck event, turned into a 2D scene |

## 8. Questions the professor may ask

| Question | Short answer |
|---|---|
| Why not train in CoppeliaSim? | The laser sweep costs about 0.22 s, so at most about 4 steps/s; PPO needs hundreds of thousands of steps. 2D runs about 500 steps/s. CoppeliaSim is for calibration and validation, which are not done yet (D-29) |
| What is the algorithm? | SB3 PPO first, then an antithetic evolution strategy on the PPO actor, scored on the success of the argmax action. Not DQN, not SAC |
| Why ES after PPO? | The deployed policy is the argmax. The PPO policy's argmax locked on one refused action (leg: 47.6 % argmax vs 99.6 % sampled). ES optimises what actually runs |
| Does ES use the reward? | No. Fitness = mean over episodes of 1 + 0.3 * (unused time share) per escape, 0 otherwise |
| How many weights, how big is the net? | 43-64-64-8 with tanh, 7,496 weights; the critic (separate 64-64) is discarded |
| Why discrete actions? | Eight (v, w) combinations at the speeds the script uses: fair comparison, and the 005-R11 speed-limit check still holds |
| Why is the robot's observation the same in training and on the robot? | The same `ObservationBuilder` class is imported by the 2D env and the ROS node (D-31); the stored golden vectors prove the numpy forward pass equals SB3 |
| How do you know it did not train on the test set? | Disjoint seed ranges; the env refuses a seed of another split; validation (not test) selects checkpoints. Caveat: the earlier PPO variants were looked at on test before the ES strategy was designed (README says so) |
| What is `free_after` and why did the policy fail it? | A 0.30 m straight advance is free at the end pose. The policy stops the moment the front reads 0.40 m, usually after turning in place, still facing the obstacle; the script backs away first. Also, the guard as specified is weak: it is near 0 for every agent on the axle footprint |
| So is the learned policy better than the scripted one? | In 2D, on success rate, time and contacts: yes, preliminarily. On the pose it leaves the robot in and on any real evidence: no. The default stays scripted and nothing was validated in CoppeliaSim |
| What if the weights are corrupt or wrong? | sha256 mismatch, wrong shapes, NaN: rejected, old weights kept, WARN logged; no weights at all: scripted escape. At run time any error: fallback sweep on the same step |
| Why only in CHARGED? | Art. VII.3: behaviour must not change while cleaning, and the robot is on the network only at the dock (the cloud is optional, Art. VII) |
| Who approves? | A human via the dashboard, only for a passing candidate (or a recorded manual override with a reason). Tokens are single-use with a random nonce |
| Is the cloud cycle proven end to end? | No: the pieces are on `main` and unit-tested; the end-to-end run on the local cluster is not recorded |
| What would you do next? | Calibrate the 2D model against the simulator (008-R19), settle the footprint (Q-18), redefine the `free_after` guard, validate on the 20 poses in CoppeliaSim (008-R21), add the bumper to the observation (Q-21) |

## 9. Honest limits

| Limit | Consequence |
|---|---|
| 2D model is not calibrated; wheel lag and gains are randomised guesses; "refuse the move" contact with no sliding | Success rates are for the 2D world only |
| Footprint centre unknown (Q-18). Axle-centred disc makes spinning free and the problem trivial (always-left reaches 99.2 %) | Headline numbers use the pessimistic `base_link` disc |
| Laser has no rear coverage; reversing is blind | Policy and script both gamble when reversing |
| `free_after` fails; the 008-R23 criterion as written is "not met" | Kept by owner decision; default `scripted` |
| Results come from 3 training seeds and one config family; per-seed spread is large (PPO alone 75 to 85 %) | Treat differences of a few points as noise |
| Worked in the lab setting only: the policy never ran in CoppeliaSim nor on a robot | No sim-to-real claim |
| Cloud cycle never run end to end; training Job and twin Job were not run in the cluster by this guide | Documented, tested in unit tests only |
| `CLAUDE.md` and `docs/architecture.md` line 187 still say `escape_server` does not load a policy on `main`; it does (PR #77, `strategy: policy`) | Documentation lag, not a code limit |
| Some PPO variants in the README were transcribed after a machine shutdown, no artifacts | Cited as "what else was tried", not as evidence |
