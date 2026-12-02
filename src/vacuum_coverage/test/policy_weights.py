"""Tiny test-weights generator: writes weights files (and the sha256 sidecar) into a test folder at test time.
Nothing generated is committed. Built on `PolicyInference.stub()` so the file goes through the real loader."""
import hashlib
import json
import os

from vacuum_coverage.core.escape_policy import N_ACTIONS, N_OBS, PolicyInference


def stub_document(action: int = 1, run_id: str = 'stub-test') -> dict:
    """Weights document of `PolicyInference.stub(action)`: zero weights, a bias that always selects `action`."""
    w, b, activation = PolicyInference.stub(action).layers[0]
    return {'format': 'vacuum-escape-policy/1', 'obs_version': 1, 'n_obs': N_OBS, 'n_actions': N_ACTIONS,
            'action_table_version': 1, 'range_cap_m': 2.0, 'n_sectors': 30, 'run_id': run_id,
            'git_sha': '0' * 40, 'config_hash': 'stub',
            'layers': [{'W': w.tolist(), 'b': b.tolist(), 'activation': activation}]}


def overflow_document() -> dict:
    """Valid and finite on disk, but 3e38 * obs overflows float32: every logit is inf, so inference raises."""
    doc = stub_document(0, 'overflow-test')
    doc['layers'] = [{'W': [[3e38] * N_OBS for _ in range(N_ACTIONS)], 'b': [0.0] * N_ACTIONS,
                      'activation': 'linear'}]
    return doc


def atomic_write(path: str, text: str) -> None:
    """Replaces the file in one step: a reader polling the folder never sees it empty or half written."""
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(text)
    os.replace(tmp, path)


def write_weights(directory, document: dict, name: str = 'policy.json', sidecar: bool = True) -> str:
    path = os.path.join(str(directory), name)
    atomic_write(path, json.dumps(document))
    if sidecar:
        with open(path, 'rb') as f:
            digest = hashlib.sha256(f.read()).hexdigest()
        atomic_write(path + '.sha256', digest + '  ' + name + '\n')
    return path
