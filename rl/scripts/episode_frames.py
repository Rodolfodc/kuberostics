"""Saves pictures of one episode (no window, no display needed): the start and the end, for the policy and for the script.

    rl/run.sh python scripts/episode_frames.py --run <part of run id> [--seed 20002] [--class corner]

Writes rl/runs/frames/<seed>_<agent>_{start,end}.png and prints the outcome of each agent on that seed. Uses
render_mode='rgb_array' (escape_rl/render.py, pygame with a dummy video driver). Seeds of the test split only.
"""
import argparse
import os
import sys
from pathlib import Path

os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
RL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RL))

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from escape_rl import runlog  # noqa: E402
from escape_rl.agents import run_policy, run_script  # noqa: E402
from escape_rl.env2d import EscapeEnv2D, load_env_config  # noqa: E402
from escape_rl.viewer import load_policy, trained_with_overrides  # noqa: E402


def save(env: EscapeEnv2D, path: Path) -> None:
    Image.fromarray(np.asarray(env.render(), dtype=np.uint8)).save(path)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True)
    ap.add_argument('--seed', type=int, default=20002)
    ap.add_argument('--class', dest='cls', choices=['corner', 'leg', 'gap', 'wall'])
    args = ap.parse_args(argv)
    hits = [p for p in runlog.RUNS_DIR.iterdir() if p.is_dir() and args.run in p.name and (p / 'weights.json').exists()]
    if len(hits) != 1:
        raise SystemExit('--run %r matches %d runs with weights' % (args.run, len(hits)))
    weights = hits[0] / 'weights.json'
    import dataclasses
    from escape_rl.robot import load_robot
    robot = dataclasses.replace(load_robot(), **trained_with_overrides(weights))
    env = EscapeEnv2D('test', load_env_config(), robot, render_mode='rgb_array')
    out = RL / 'runs' / 'frames'
    out.mkdir(parents=True, exist_ok=True)
    policy = load_policy(str(weights))
    act = policy.act
    for agent, run in (('policy', lambda: run_policy(env, args.seed, act, fallback=False, cls=args.cls)),
                       ('script', lambda: run_script(env, args.seed, full=False, cls=args.cls))):
        env.reset(options={'episode_seed': args.seed, **({'cls': args.cls} if args.cls else {})})
        save(env, out / ('%d_%s_start.png' % (args.seed, agent)))
        row = run()
        save(env, out / ('%d_%s_end.png' % (args.seed, agent)))
        print('%-6s seed %d class %-6s success %-5s time %s s  contact steps %d' % (
            agent, args.seed, row['cls'], row['success'], row['time_to_success_s'], row['contacts']))
    print('pictures in %s' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
