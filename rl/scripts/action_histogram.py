"""Diagnosis of a failing class: which actions a policy takes, and whether sampling actions would have helped.

    rl/run.sh python scripts/action_histogram.py --run <part of run id> [--class leg --class gap] [--split val]

For each class it runs the same episodes twice, policy phase only: with the argmax (what the robot does, 008-R13) and
with actions sampled from the softmax of the same logits (what PPO did while training). If sampling solves many more
episodes, the policy is stuck repeating its argmax; if both fail, it never learned the manoeuvre.
"""
import argparse
import collections
import dataclasses
import json
import sys
from pathlib import Path

import numpy as np

RL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RL))

from escape_rl import runlog  # noqa: E402
from escape_rl.agents import run_policy  # noqa: E402
from escape_rl.env2d import EscapeEnv2D, load_env_config  # noqa: E402
from escape_rl.robot import load_robot  # noqa: E402
from vacuum_coverage.core.escape_policy import PolicyInference  # noqa: E402


def sampled_actor(policy: PolicyInference, rng: np.random.Generator):
    def act(obs) -> int:
        z = np.asarray(policy.logits(obs), dtype=np.float64)
        p = np.exp(z - z.max())
        return int(rng.choice(len(p), p=p / p.sum()))
    return act


def recording(act, counter):
    def wrapped(obs) -> int:
        a = act(obs)
        counter[a] += 1
        return a
    return wrapped


def measure(env, act, seeds) -> dict:
    """Success rate of `act` over `seeds`, and the action counts of the successful and the failed episodes."""
    hist = {True: collections.Counter(), False: collections.Counter()}
    wins = 0
    for seed in seeds:
        counter = collections.Counter()
        ok = bool(run_policy(env, seed, recording(act, counter), fallback=False)['success'])
        hist[ok].update(counter)
        wins += ok
    return {'success': wins / len(seeds), 'hist_ok': sorted(hist[True].items()), 'hist_fail': sorted(hist[False].items())}


def find_run(part: str) -> Path:
    hits = [p for p in runlog.RUNS_DIR.iterdir() if p.is_dir() and part in p.name and (p / 'weights.json').exists()]
    if len(hits) != 1:
        raise SystemExit('run %r matches %d runs with weights' % (part, len(hits)))
    return hits[0]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True)
    ap.add_argument('--class', dest='classes', action='append', choices=['corner', 'leg', 'gap', 'wall'])
    ap.add_argument('--split', default='val', choices=['train', 'val'])
    ap.add_argument('--per-class', type=int, default=250)
    args = ap.parse_args(argv)
    run = find_run(args.run)
    overrides = json.loads((run / 'record.json').read_text()).get('robot_overrides', {})
    env_cfg = load_env_config()
    env = EscapeEnv2D(args.split, env_cfg, dataclasses.replace(load_robot(), **overrides))
    policy = PolicyInference()
    ok, reason = policy.load(str(run / 'weights.json'))
    if not ok:
        raise SystemExit('weights rejected: %s' % reason)
    lo, hi = env_cfg['seeds'][args.split]
    for cls in args.classes or ['leg', 'gap']:
        index = env_cfg['classes'].index(cls)
        seeds = [s for s in range(lo, hi + 1) if s % 4 == index][:args.per_class]
        for name, act in (('argmax', policy.act), ('sampled', sampled_actor(policy, np.random.default_rng(0)))):
            print(cls, name, measure(env, act, seeds))
    return 0


if __name__ == '__main__':
    sys.exit(main())
