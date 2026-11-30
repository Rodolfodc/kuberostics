"""Writes the weights JSON (008-R12), its .sha256 sidecar and golden.json from a saved SB3 PPO checkpoint, then checks parity.

    rl/run.sh python scripts/export.py --run <run_id> [--checkpoint best_model]    # writes into the run directory
    rl/run.sh python scripts/export.py --model path/model.zip --out dir/
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

RL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RL))

from stable_baselines3 import PPO  # noqa: E402

from escape_rl import runlog  # noqa: E402
from escape_rl.env2d import EscapeEnv2D, config_hash, load_env_config  # noqa: E402
from escape_rl.export import collect_observations, export_weights, parity, write_golden  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--run')
    ap.add_argument('--checkpoint', default='best_model')
    ap.add_argument('--model')
    ap.add_argument('--out')
    ap.add_argument('--rows', type=int, default=300)
    a = ap.parse_args(argv)
    if a.run:
        hits = [p for p in runlog.RUNS_DIR.iterdir() if p.is_dir() and a.run in p.name]
        if len(hits) != 1:
            raise SystemExit('run %r matches %d runs' % (a.run, len(hits)))
        out, model_path = hits[0], hits[0] / 'checkpoints' / (a.checkpoint + '.zip')
        rec = json.loads((out / 'record.json').read_text())
        run_id, sha, chash = rec['run_id'], rec['git_sha'], rec['config_hash']
    else:
        out, model_path = Path(a.out), Path(a.model)
        run_id, sha, chash = 'manual', runlog.git_info()['git_sha'], config_hash(load_env_config())
    model = PPO.load(str(model_path), device='cpu')
    digest = export_weights(model, out / 'weights.json', run_id, sha, chash)
    env = EscapeEnv2D('test')
    obs = collect_observations(env, lambda o: int(model.predict(o, deterministic=True)[0]), a.rows, range(20000, 20400),
                               np.random.default_rng(0))
    print('golden', write_golden(model, out / 'golden.json', obs))
    res = parity(out / 'weights.json', out / 'golden.json')
    print('weights sha256', digest, '\nparity', res)
    return 0 if res['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
