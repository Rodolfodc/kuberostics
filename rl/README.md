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

## Layout

```
Dockerfile, requirements.txt, requirements.lock.txt, run.sh   the training image and how to run in it
configs/robot.yaml                                            the robot (this file's section above)
escape_rl/                                                    the 2D environment (importable package)
scripts/                                                      train, evaluate, export, list_runs, tensorboard
tests/                                                        pytest, run with rl/run.sh python -m pytest
runs/                                                         gitignored: every training run and the registry
```
