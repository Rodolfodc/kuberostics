"""One generation of the evolution strategy on a toy problem, printed step by step (escape_rl/es.py).

    rl/run.sh python scripts/es_step_demo.py [--sigma 0.1] [--lr 0.1] [--pairs 2]

The "policy" is three numbers and the "fitness" of a candidate is minus its squared distance to a target, so you can
check by eye that theta moves toward the target. In the real run the candidate is the 7,496 weights of the actor and the
fitness is the mean escape score over episodes (scripts/train_es.py, `_score`). The same class does the update.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from escape_rl.es import EvolutionStrategy, centred_ranks  # noqa: E402

np.set_printoptions(precision=3, suppress=True, linewidth=120)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--sigma', type=float, default=0.1)
    ap.add_argument('--lr', type=float, default=0.1)
    ap.add_argument('--pairs', type=int, default=2)
    args = ap.parse_args(argv)
    target = np.array([1.0, -1.0, 0.5], dtype=np.float32)
    theta = np.zeros(3, dtype=np.float32)
    es = EvolutionStrategy(theta, args.sigma, args.lr, args.pairs, np.random.default_rng(0))
    print('theta            ', es.theta, '  target', target)
    candidates = es.ask()
    print('noise e (pairs x weights)\n', es._noise)
    print('candidates: theta + sigma*e, then theta - sigma*e\n', candidates)
    scores = -((candidates - target) ** 2).sum(axis=1)
    print('fitness (minus squared distance to the target)\n ', scores)
    u = centred_ranks(scores)
    print('centred ranks in [-0.5, 0.5]\n ', u)
    diff = u[:args.pairs] - u[args.pairs:]
    print('rank(+e) - rank(-e) per pair\n ', diff)
    print('gradient estimate = diff @ e / (pairs * sigma)\n ', diff @ es._noise / (args.pairs * args.sigma))
    es.tell(scores)
    print('theta after one Adam step', es.theta, ' distance to target before %.3f after %.3f' % (
        np.linalg.norm(target), np.linalg.norm(target - es.theta)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
