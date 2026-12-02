"""Training Job of the cloud cycle (009b-R14): train traps -> PPO -> evolution strategy -> export -> candidate.

    scripts/train_job.py [--timesteps N] [--generations N] [--max-minutes M] [--workers N] [--trap-fraction F]

Environment (deploy/k8s/training-job.yaml.tpl): RUN_ID, S3_ENDPOINT, S3_ACCESS_KEY, S3_SECRET_KEY, RL_RUNS_DIR,
RL_GIT_SHA. The training itself is `train.py` and `train_es.py`, run as child processes with generated configs; the
trap documents are part of the generated env config, so the config hash of the run covers them.
Uploads to `policies/candidates/<RUN_ID>/`: escape_policy.json, .sha256, golden.json, train.json. Never `approved/`.
"""
import argparse
import dataclasses
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import yaml

RL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RL))

from envs.traps import usable_docs  # noqa: E402
from escape_rl import cloud  # noqa: E402
from escape_rl.object_store import store_from_env  # noqa: E402
from escape_rl.robot import load_robot  # noqa: E402

PPO_NAME, ES_NAME = 'cloud_ppo', 'cloud_es'


def parse_args(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=str(RL / 'configs' / 'cloud_job.yaml'))
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--timesteps', type=int)
    ap.add_argument('--generations', type=int)
    ap.add_argument('--max-minutes', type=float)
    ap.add_argument('--val-episodes', type=int)
    ap.add_argument('--trap-fraction', type=float)
    ap.add_argument('--workers', type=int, help='parallel workers of the evolution strategy (default: the CPU limit)')
    return ap.parse_args(argv)


def load_job_config(args) -> dict:
    """`cloud_job.yaml` with the command line applied. Base config paths become absolute."""
    path = Path(args.config).resolve()
    job = yaml.safe_load(path.read_text())
    for key in ('env_config', 'robot_config', 'ppo_base', 'es_base'):
        job[key] = str((path.parent / job[key]).resolve())
    for section, key, value in (('ppo', 'total_timesteps', args.timesteps), ('es', 'generations', args.generations),
                                ('es', 'max_minutes', args.max_minutes), ('traps', 'trap_fraction', args.trap_fraction)):
        if value is not None:
            job[section][key] = value
    if args.val_episodes is not None:
        job['val_episodes'] = args.val_episodes
    if not 0.0 < job['traps']['trap_fraction'] <= 1.0:
        raise cloud.JobError('trap_fraction must be in (0, 1]')
    return job


def write_configs(job: dict, trap_docs: list, work: Path, seed: int, workers: int) -> dict:
    """The env, PPO and strategy configs of this run, under `work`. Returns their paths and the robot overrides."""
    env_cfg = yaml.safe_load(Path(job['env_config']).read_text())
    env_cfg['trap_fraction'] = job['traps']['trap_fraction']
    env_cfg['traps'] = [cloud.compact_trap(d) for d in trap_docs]
    paths = {'env': work / 'env.yaml', 'ppo': work / 'ppo.yaml', 'es': work / 'es.yaml'}
    paths['env'].write_text(yaml.safe_dump(env_cfg, sort_keys=False))
    common = {'env_config': str(paths['env']), 'robot_config': job['robot_config'], 'seed': seed}

    ppo = yaml.safe_load(Path(job['ppo_base']).read_text())
    steps = job['ppo']['total_timesteps']
    ppo.update(common, name=PPO_NAME, total_timesteps=steps, checkpoint_every_steps=steps)
    ppo['evaluation'].update(episodes=job['val_episodes'], every_steps=min(ppo['evaluation']['every_steps'], steps))

    es = yaml.safe_load(Path(job['es_base']).read_text())
    es.update(common, name=ES_NAME, workers=workers, init_run=PPO_NAME,
              robot_overrides=ppo.get('robot_overrides', {}))       # both stages train in the same world
    es['es'].update(generations=job['es']['generations'], max_minutes=job['es']['max_minutes'])
    es['evaluation']['episodes'] = job['val_episodes']

    paths['ppo'].write_text(yaml.safe_dump(ppo, sort_keys=False))
    paths['es'].write_text(yaml.safe_dump(es, sort_keys=False))
    return {**paths, 'robot_overrides': ppo.get('robot_overrides', {})}


def run_script(argv: list, runs_dir: Path) -> None:
    """One training script as a child process that records under `runs_dir`."""
    env = {**os.environ, 'RL_RUNS_DIR': str(runs_dir)}
    subprocess.run([sys.executable, str(RL / 'scripts' / argv[0]), *argv[1:]], env=env, check=True)


def only_run(runs_dir: Path, name: str) -> Path:
    hits = [p for p in runs_dir.iterdir() if p.is_dir() and '_%s_s' % name in p.name]
    if len(hits) != 1:
        raise cloud.JobError('expected one %s run, found %d' % (name, len(hits)))
    return hits[0]


def cap_strategy(es_config: Path, total_min: float, elapsed_s: float) -> float:
    """Rewrites the strategy's time cap for the time that is left. Returns the cap."""
    es = yaml.safe_load(es_config.read_text())
    es['es']['max_minutes'] = cloud.es_minutes(es['es']['max_minutes'], total_min, elapsed_s)
    es_config.write_text(yaml.safe_dump(es, sort_keys=False))
    return es['es']['max_minutes']


def train(configs: dict, runs_dir: Path, run=run_script, total_min: float = float('inf'), clock=time.monotonic):
    """PPO, then the strategy started from its best checkpoint. Returns the two run directories and the strategy's cap."""
    started = clock()
    run(['train.py', '--config', str(configs['ppo'])], runs_dir)
    ppo_run = only_run(runs_dir, PPO_NAME)
    es_cap = cap_strategy(configs['es'], total_min, clock() - started)
    run(['train_es.py', '--config', str(configs['es']), '--init', ppo_run.name], runs_dir)
    return ppo_run, only_run(runs_dir, ES_NAME), es_cap


def candidate_of(es_run: Path):
    """Weights and golden bytes of the strategy run, refused unless the export parity holds (008-R13)."""
    summary = json.loads((es_run / 'summary.json').read_text())
    parity = cloud.require_golden_rows(summary.get('parity', {}))
    if not parity.get('ok'):
        raise cloud.JobError('export parity failed: %s' % parity)
    return (es_run / 'weights.json').read_bytes(), (es_run / 'golden.json').read_bytes(), summary


def main(argv=None, env=os.environ, store=None, run=run_script) -> int:
    args = parse_args(argv)
    run_id = cloud.require_run_id(env.get('RUN_ID'))
    store = store if store is not None else store_from_env(env)
    cloud.require_new_run_id(store, run_id)                      # before hours of training, not after
    job = load_job_config(args)
    docs, fetched = cloud.fetch_traps(store, heldout=False, max_traps=job['traps']['max_traps'])
    base = yaml.safe_load(Path(job['ppo_base']).read_text())
    robot = dataclasses.replace(load_robot(job['robot_config']), **base.get('robot_overrides', {}))
    docs, placed = usable_docs(docs, robot)
    counts = {**fetched, **placed}
    print(json.dumps({'event': 'train_traps', **counts}), flush=True)
    if not docs:
        raise cloud.JobError('no usable train trap: %s' % counts)

    runs_root = Path(env.get('RL_RUNS_DIR') or RL / 'runs')
    runs_root.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='job_%s_' % run_id, dir=runs_root))
    workers = args.workers or cloud.read_cpu_budget()
    configs = write_configs(job, docs, work, args.seed, workers)
    ppo_run, es_run, es_cap = train(configs, work / 'runs', run, job['total_minutes'])

    weights, golden, summary = candidate_of(es_run)
    doc = {'run_id': run_id, 'git_sha': env.get('RL_GIT_SHA', 'unknown'),
           'config_hash': json.loads(weights)['config_hash'], 'seed': args.seed,
           'robot_overrides': configs['robot_overrides'],
           'traps': {**counts, 'set_sha256': cloud.trap_set_sha256(docs), 'trap_fraction': job['traps']['trap_fraction'],
                     'ids': [d['trap_id'] for d in docs]},
           'budget': {'ppo_timesteps': job['ppo']['total_timesteps'], 'es': job['es'], 'workers': workers,
                      'val_episodes': job['val_episodes'], 'es_max_minutes_used': es_cap,
                      'es_generations_run': summary.get('generations')},
           'ppo_run': ppo_run.name, 'es_run': es_run.name, 'best_val': summary.get('best_val'),
           'parity': summary['parity']}
    digest = cloud.upload_candidate(store, run_id, weights, golden, doc)
    print(json.dumps({'event': 'candidate_uploaded', 'run_id': run_id, 'sha256': digest,
                      'best_val_success': summary.get('best_val_success')}), flush=True)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except cloud.JobError as exc:
        sys.exit('training job: %s' % exc)
