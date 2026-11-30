"""Export of a trained SB3 PPO actor to the weights file of 008-R12, and the golden vectors for the parity check.

Toolbox (D-19): reads a model, writes files. The robot never imports torch or SB3: it loads the JSON with the numpy
`PolicyInference` of `vacuum_coverage.core.escape_policy`.

The actor of SB3 PPO is `obs -> Linear -> tanh -> Linear -> tanh -> Linear` (`mlp_extractor.policy_net` then
`action_net`). The raw output of the last layer is what is exported and compared. Do NOT use
`get_distribution(...).distribution.logits`: torch normalises those (log-softmax), which shifts every row.
"""
import hashlib
import json
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np
import torch
from torch import nn

from vacuum_coverage.core.escape_policy import (ACTION_TABLE_VERSION, N_ACTIONS, N_OBS, N_SECTORS, OBS_VERSION,
                                                RANGE_CAP_M, WEIGHTS_FORMAT)


def actor_layers(model) -> List[dict]:
    """The actor of an SB3 PPO model as `[{'W': rows (out, in), 'b': list, 'activation': 'tanh'|'linear'}, ...]`."""
    policy = model.policy
    seq = list(policy.mlp_extractor.policy_net) + [policy.action_net]
    layers: List[dict] = []
    for i, m in enumerate(seq):
        if isinstance(m, nn.Linear):
            layers.append({'W': m.weight.detach().cpu().numpy().astype(np.float64).tolist(),
                           'b': m.bias.detach().cpu().numpy().astype(np.float64).tolist(), 'activation': 'linear'})
        elif isinstance(m, nn.Tanh):
            if not layers:
                raise ValueError('activation before the first Linear')
            layers[-1]['activation'] = 'tanh'
        else:
            raise ValueError('unsupported module in the actor: %r' % (m,))
    return layers


def raw_logits(model, obs: np.ndarray) -> np.ndarray:
    """Output of the actor's last layer for a batch of observations, float32 (not log-softmax)."""
    policy = model.policy
    with torch.no_grad():
        x = torch.as_tensor(np.asarray(obs, dtype=np.float32).reshape(-1, N_OBS))
        out = policy.action_net(policy.mlp_extractor.policy_net(x))
    return out.cpu().numpy()


def write_with_sidecar(path: Path, data: dict) -> str:
    """Writes the JSON and `<path>.sha256` (`<hex>  <name>`), returns the hex digest."""
    raw = json.dumps(data, sort_keys=True, indent=None, separators=(',', ':')).encode()
    path.write_bytes(raw)
    digest = hashlib.sha256(raw).hexdigest()
    Path(str(path) + '.sha256').write_text('%s  %s\n' % (digest, path.name))
    return digest


def export_weights(model, out_path, run_id: str, git_sha: str, config_hash: str) -> str:
    """Writes the weights JSON of 008-R12 and its sidecar. Returns the sha256."""
    doc = {'format': WEIGHTS_FORMAT, 'obs_version': OBS_VERSION, 'n_obs': N_OBS, 'n_actions': N_ACTIONS,
           'action_table_version': ACTION_TABLE_VERSION, 'n_sectors': N_SECTORS, 'range_cap_m': RANGE_CAP_M,
           'layers': actor_layers(model), 'run_id': run_id, 'git_sha': git_sha, 'config_hash': config_hash}
    return write_with_sidecar(Path(out_path), doc)


def collect_observations(env, act: Callable[[np.ndarray], int], n_rows: int, seeds, rng: np.random.Generator) -> np.ndarray:
    """Observations from episodes on the given seeds. Every second episode uses random actions, so the rows are not
    only the states a good policy visits."""
    rows: List[np.ndarray] = []
    for i, s in enumerate(seeds):
        obs, _ = env.reset(options={'episode_seed': int(s)})
        use_random = i % 2 == 1
        done = False
        while not done and len(rows) < n_rows:
            rows.append(obs.copy())
            a = int(rng.integers(N_ACTIONS)) if use_random else act(obs)
            obs, _, te, tr, _ = env.step(a)
            done = te or tr
        if len(rows) >= n_rows:
            break
    return np.asarray(rows, dtype=np.float32)


def write_golden(model, out_path, observations: np.ndarray) -> Dict[str, float]:
    """`golden.json`: the observations with the logits and argmax SB3 computes for each (008-R12)."""
    logits = raw_logits(model, observations)
    top2 = np.sort(logits, axis=1)[:, -2:]
    margin = top2[:, 1] - top2[:, 0]
    rows = [{'obs': o.astype(float).tolist(), 'logits': l.astype(float).tolist(), 'argmax': int(np.argmax(l)),
             'margin': float(m)} for o, l, m in zip(observations, logits, margin)]
    Path(out_path).write_text(json.dumps({'obs_version': OBS_VERSION, 'rows': rows}, separators=(',', ':')))
    return {'rows': len(rows), 'near_ties': int((margin < 1e-4).sum())}


def parity(weights_path, golden_path, atol: float = 1e-4, min_margin: float = 1e-4) -> Dict[str, float]:
    """Reloads the weights with `PolicyInference` and compares with the golden rows (008-R13)."""
    from vacuum_coverage.core.escape_policy import PolicyInference
    p = PolicyInference()
    ok, reason = p.load(str(weights_path))
    if not ok:
        raise ValueError('weights rejected: %s' % reason)
    rows = json.loads(Path(golden_path).read_text())['rows']
    max_err, agree, counted, near = 0.0, 0, 0, 0
    for r in rows:
        lg = np.asarray(p.logits(r['obs']), dtype=np.float64)
        max_err = max(max_err, float(np.max(np.abs(lg - np.asarray(r['logits'])))))
        if r['margin'] >= min_margin:
            counted += 1
            agree += int(p.act(r['obs']) == r['argmax'])
        else:
            near += 1
    return {'rows': len(rows), 'max_logit_error': max_err, 'argmax_checked': counted, 'argmax_agree': agree,
            'near_ties': near, 'ok': bool(max_err <= atol and agree == counted)}
