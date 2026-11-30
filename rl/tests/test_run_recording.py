"""008-R11: a training run leaves a complete record and a registry line; list_runs reads them."""
import csv
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

RL = Path(__file__).resolve().parents[1]


@pytest.fixture(scope='module')
def finished_run(tmp_path_factory):
    tmp = tmp_path_factory.mktemp('runs')
    cfg = yaml.safe_load((RL / 'configs' / 'ppo_short.yaml').read_text())
    cfg.update({'total_timesteps': 1024, 'n_envs': 2, 'name': 'unit'})
    cfg['ppo'].update({'n_steps': 128, 'batch_size': 64})
    cfg['evaluation'].update({'every_steps': 512, 'episodes': 8})
    cfg['golden_rows'] = 50
    cfg['checkpoint_every_steps'] = 512
    cfg_dir = tmp / 'cfg'
    cfg_dir.mkdir()
    for n in ('env_v1.yaml', 'robot.yaml'):
        (cfg_dir / n).write_text((RL / 'configs' / n).read_text())
    (cfg_dir / 'ppo_unit.yaml').write_text(yaml.safe_dump(cfg))
    env = dict(os.environ, RL_RUNS_DIR=str(tmp / 'runs'), RL_GIT_SHA='0123456789abcdef', RL_GIT_DIRTY_FILES='0')
    (tmp / 'runs').mkdir()
    out = subprocess.run([sys.executable, str(RL / 'scripts' / 'train.py'), '--config', str(cfg_dir / 'ppo_unit.yaml')],
                         env=env, capture_output=True, text=True, timeout=600)
    assert out.returncode == 0, out.stdout[-2000:] + out.stderr[-2000:]
    return tmp / 'runs', env


def test_run_directory_contents(finished_run):
    runs, _ = finished_run
    (run,) = [p for p in runs.iterdir() if p.is_dir()]
    for name in ('record.json', 'summary.json', 'episodes.csv', 'eval.csv', 'weights.json', 'weights.json.sha256', 'golden.json'):
        assert (run / name).exists(), name
    for d in ('tensorboard', 'checkpoints', 'configs'):
        assert any((run / d).iterdir()), d
    rec = json.loads((run / 'record.json').read_text())
    assert rec['git_sha'] == '0123456789abcdef' and len(rec['config_hash']) == 64
    assert rec['versions']['stable_baselines3'] == '2.9.2' and rec['seeds']['ppo_and_env'] == 1
    assert (run / 'configs' / 'robot.yaml').exists() and (run / 'configs' / 'env_v1.yaml').exists()
    assert any(p.name.startswith('events.out.tfevents') for p in (run / 'tensorboard').rglob('*'))
    summ = json.loads((run / 'summary.json').read_text())
    assert summ['status'] == 'completed' and summ['steps'] >= 1024 and summ['parity']['ok']
    with open(run / 'episodes.csv') as f:
        rows = list(csv.DictReader(f))
    assert rows and {'cls', 'return', 'length', 'success', 'contacts', 'time_to_success_s'} <= set(rows[0])


def test_registry_line_and_listing(finished_run):
    runs, env = finished_run
    with open(runs / 'index.csv') as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 1 and rows[0]['status'] == 'completed' and rows[0]['git_sha'] == '0123456789ab'
    for col in ('run_id', 'date', 'config_hash', 'steps', 'final_val_success', 'wall_time_s'):
        assert rows[0][col] != ''
    out = subprocess.run([sys.executable, str(RL / 'scripts' / 'list_runs.py')], env=env, capture_output=True, text=True)
    assert rows[0]['run_id'] in out.stdout
    out = subprocess.run([sys.executable, str(RL / 'scripts' / 'list_runs.py'), '--show', 'unit'], env=env, capture_output=True, text=True)
    assert out.returncode == 0 and 'validation curve' in out.stdout
    out = subprocess.run([sys.executable, str(RL / 'scripts' / 'list_runs.py'), '--compare', 'unit'], env=env, capture_output=True, text=True)
    assert out.returncode == 0 and 'config keys that differ' in out.stdout
