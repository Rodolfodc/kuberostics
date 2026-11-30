"""008-R12, R13: the exported weights reproduce SB3's raw logits through the numpy PolicyInference."""
import json
import math

import numpy as np
import pytest
from stable_baselines3 import PPO

from escape_rl.env2d import EscapeEnv2D
from escape_rl.export import actor_layers, collect_observations, export_weights, parity, raw_logits, write_golden
from vacuum_coverage.core.escape_policy import PolicyInference


@pytest.fixture(scope='module')
def model():
    env = EscapeEnv2D('train')
    m = PPO('MlpPolicy', env, n_steps=64, batch_size=64, seed=3, device='cpu', verbose=0)
    m.learn(256)                                  # a few updates, so the weights are not the initial ones
    return m


def test_actor_layers_are_the_sb3_default(model):
    layers = actor_layers(model)
    assert [(len(l['W']), len(l['W'][0]), l['activation']) for l in layers] == [(64, 43, 'tanh'), (64, 64, 'tanh'), (8, 64, 'linear')]


def test_parity_with_sb3(tmp_path, model):
    env = EscapeEnv2D('test')
    obs = collect_observations(env, lambda o: int(model.predict(o, deterministic=True)[0]), 250, range(20000, 20100),
                               np.random.default_rng(0))
    assert obs.shape == (250, 43)
    export_weights(model, tmp_path / 'w.json', 'test_run', 'abc123', 'hash')
    info = write_golden(model, tmp_path / 'golden.json', obs)
    assert info['rows'] == 250
    res = parity(tmp_path / 'w.json', tmp_path / 'golden.json')
    assert res['max_logit_error'] <= 1e-4 and res['argmax_agree'] == res['argmax_checked'] and res['ok']
    assert res['argmax_checked'] + res['near_ties'] == 250


def test_loaded_policy_matches_predict(tmp_path, model):
    export_weights(model, tmp_path / 'w.json', 'test_run', 'abc123', 'hash')
    p = PolicyInference()
    ok, reason = p.load(str(tmp_path / 'w.json'))
    assert ok, reason
    env = EscapeEnv2D('test')
    obs, _ = env.reset(options={'episode_seed': 20002})
    for _ in range(10):
        lg = raw_logits(model, obs)[0]
        assert np.allclose(p.logits(obs), lg, atol=1e-4)
        if np.sort(lg)[-1] - np.sort(lg)[-2] > 1e-4:
            assert p.act(obs) == int(model.predict(obs, deterministic=True)[0])
        obs, _, te, tr, _ = env.step(p.act(obs))
        if te or tr:
            break


def test_file_fields_and_sidecar(tmp_path, model):
    sha = export_weights(model, tmp_path / 'w.json', 'run_x', 'gitsha', 'cfghash')
    doc = json.loads((tmp_path / 'w.json').read_text())
    assert doc['format'] == 'vacuum-escape-policy/1' and doc['obs_version'] == 1 and doc['n_obs'] == 43
    assert doc['n_actions'] == 8 and doc['action_table_version'] == 1 and doc['range_cap_m'] == 2.0 and doc['n_sectors'] == 30
    assert (doc['run_id'], doc['git_sha'], doc['config_hash']) == ('run_x', 'gitsha', 'cfghash')
    side = (tmp_path / 'w.json.sha256').read_text().split()
    assert side[0] == sha and side[1] == 'w.json'
    (tmp_path / 'w.json').write_text((tmp_path / 'w.json').read_text().replace('run_x', 'run_y'))
    ok, reason = PolicyInference().load(str(tmp_path / 'w.json'))
    assert not ok and 'sha256' in reason                      # a tampered file is rejected by the sidecar check


def test_log_softmax_would_not_match(model):
    """Why raw_logits is used: the distribution's logits are normalised and shifted per row."""
    import torch
    env = EscapeEnv2D('test')
    obs, _ = env.reset(options={'episode_seed': 20002})
    raw = raw_logits(model, obs)[0]
    dist = model.policy.get_distribution(torch.as_tensor(obs).unsqueeze(0)).distribution.logits[0].detach().numpy()
    assert not np.allclose(raw, dist, atol=1e-4)
    assert np.allclose(raw - raw.max() - math.log(np.exp(raw - raw.max()).sum()), dist, atol=1e-4)
