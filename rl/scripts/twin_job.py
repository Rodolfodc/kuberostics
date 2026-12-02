"""Digital twin Job of the cloud cycle (009b-R15, D-33): the 008 evaluation of a candidate on the held-out traps.

    scripts/twin_job.py [--target-episodes N] [--workers N]

Environment (deploy/k8s/twin-job.yaml.tpl): RUN_ID (the candidate), S3_ENDPOINT, S3_ACCESS_KEY, S3_SECRET_KEY.
Writes `policies/candidates/<RUN_ID>/eval.json`: the 008-R20 metrics per strategy and `"pass"` by the 008-R23 rule.
A failing candidate is a normal result (exit 0); approving it anyway is a manual step of the dashboard.
"""
import argparse
import dataclasses
import json
import multiprocessing as mp
import os
import sys
import tempfile
from pathlib import Path

import yaml

RL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RL))

from envs.traps import normalise_class_hint, usable_docs  # noqa: E402
from escape_rl import cloud  # noqa: E402
from escape_rl.agents import run_policy, run_script  # noqa: E402
from escape_rl.env2d import EscapeEnv2D  # noqa: E402
from escape_rl.evaluation import summarize  # noqa: E402
from escape_rl.export import parity  # noqa: E402
from escape_rl.object_store import store_from_env  # noqa: E402
from escape_rl.robot import load_robot  # noqa: E402
from vacuum_coverage.core.escape_policy import PolicyInference  # noqa: E402

STRATEGIES = ('policy', 'script_primary', 'script_full', 'policy_fallback', 'spin_baseline')
_POLICIES = {}


def _policy(path: str) -> PolicyInference:
    if path not in _POLICIES:
        p = PolicyInference()
        ok, reason = p.load(path)
        if not ok:
            raise cloud.JobError('candidate weights rejected: %s' % reason)
        _POLICIES[path] = p
    return _POLICIES[path]


def run_strategy(name: str, env: EscapeEnv2D, seed: int, weights: str) -> dict:
    match name:
        case 'script_primary' | 'script_full':
            return run_script(env, seed, full=name == 'script_full')
        case 'spin_baseline':
            return run_policy(env, seed, lambda obs: 2, fallback=False)        # always turn left: nothing learned
        case 'policy' | 'policy_fallback':
            return run_policy(env, seed, _policy(weights).act, fallback=name == 'policy_fallback')
    raise ValueError('unknown strategy %r' % name)


def evaluate_trap(job) -> list:
    """Every strategy on the same seeds in one trap, so the comparison is paired."""
    env_cfg, robot, doc, seeds, weights = job
    env = EscapeEnv2D('test', {**env_cfg, 'traps': [doc], 'trap_fraction': 1.0}, robot)
    hint = normalise_class_hint(doc.get('class_hint'))
    return [{**run_strategy(name, env, seed, weights), 'strategy': name, 'class_hint': hint}
            for seed in seeds for name in STRATEGIES]


def trap_jobs(env_cfg: dict, robot, docs: list, per_trap: int, weights: str) -> list:
    """One job per held-out trap; the episode seeds come from the test range."""
    lo, hi = env_cfg['seeds']['test']
    return [(env_cfg, robot, cloud.compact_trap(doc), [lo + (i * per_trap + k) % (hi - lo + 1) for k in range(per_trap)],
             weights) for i, doc in enumerate(docs)]


def run_jobs(jobs: list, workers: int) -> list:
    if workers <= 1 or len(jobs) <= 1:
        parts = [evaluate_trap(j) for j in jobs]
    else:
        with mp.get_context('spawn').Pool(workers) as pool:
            parts = pool.map(evaluate_trap, jobs, chunksize=1)
    return [row for part in parts for row in part]


def aggregate(rows: list) -> dict:
    by_strategy = {s: [r for r in rows if r['strategy'] == s] for s in STRATEGIES}
    hints = sorted({r['class_hint'] for r in rows})
    return {'strategies': {s: summarize(rs) for s, rs in by_strategy.items() if rs},
            'by_class_hint': {h: {s: summarize([r for r in rs if r['class_hint'] == h]) for s, rs in by_strategy.items() if rs}
                              for h in hints}}


def check_parity(directory: Path):
    """008-R13 on the candidate's golden vectors; `ok` is None when there are none to check."""
    golden = directory / 'golden.json'
    if not golden.is_file():
        return {'ok': None}
    try:
        return cloud.require_golden_rows(parity(directory / cloud.WEIGHTS_NAME, golden))
    except (ValueError, KeyError, TypeError) as exc:
        return {'ok': False, 'error': str(exc)[:200]}


def evaluate_candidate(store, run_id: str, directory: Path, job: dict, workers: int) -> dict:
    """The whole `eval.json` document of one candidate."""
    cloud.download_candidate(store, run_id, directory)
    weights = str(directory / cloud.WEIGHTS_NAME)
    _policy(weights)                                                      # a rejected file stops the job here
    # the world of the committed training base, whatever the candidate says about itself
    overrides = yaml.safe_load(Path(job['ppo_base']).read_text()).get('robot_overrides', {})
    robot = dataclasses.replace(load_robot(job['robot_config']), **overrides)
    env_cfg = yaml.safe_load(Path(job['env_config']).read_text())
    docs, fetched = cloud.fetch_traps(store, heldout=True, max_traps=job['traps']['max_traps'])
    docs, placed = usable_docs(docs, robot)
    per_trap = cloud.episodes_per_trap(len(docs), job['twin']['target_episodes'], job['twin']['max_episodes_per_trap'])
    results = aggregate(run_jobs(trap_jobs(env_cfg, robot, docs, per_trap, weights), workers))
    par = check_parity(directory)
    passed, reasons = cloud.verdict(results['strategies'], par['ok'])
    return {'run_id': run_id, 'pass': passed, 'reasons': reasons,
            'rule': '008-R23 on held-out traps: policy success and free_after not below script_primary, and parity',
            'sha256': _policy(weights).sha256, 'robot_overrides': overrides, 'git_sha': os.environ.get('RL_GIT_SHA', 'unknown'),
            'heldout_traps': {**fetched, **placed, 'set_sha256': cloud.trap_set_sha256(docs),
                              'ids': [d['trap_id'] for d in docs]},
            'episodes_per_trap': per_trap, 'parity': par, **results,
            'limits': '2D model not calibrated; a trap from one front scan has nothing behind the robot'}


def main(argv=None, env=os.environ, store=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=str(RL / 'configs' / 'cloud_job.yaml'))
    ap.add_argument('--target-episodes', type=int)
    ap.add_argument('--workers', type=int)
    args = ap.parse_args(argv)
    run_id = cloud.require_run_id(env.get('RUN_ID'))
    store = store if store is not None else store_from_env(env)
    path = Path(args.config).resolve()
    job = yaml.safe_load(path.read_text())
    job.update({k: str(path.parent / job[k]) for k in ('env_config', 'robot_config', 'ppo_base')})
    if args.target_episodes is not None:
        job['twin']['target_episodes'] = args.target_episodes
    with tempfile.TemporaryDirectory() as tmp:
        doc = evaluate_candidate(store, run_id, Path(tmp), job, args.workers or cloud.read_cpu_budget())
    store.put(cloud.POLICY_BUCKET, cloud.candidate_key(run_id, 'eval.json'), cloud.strict_json(doc))
    print(json.dumps({'event': 'twin_done', 'run_id': run_id, 'pass': doc['pass'], 'reasons': doc['reasons'],
                      'success_rate': {s: v['success_rate'] for s, v in doc['strategies'].items()}}), flush=True)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except cloud.JobError as exc:
        sys.exit('twin job: %s' % exc)
