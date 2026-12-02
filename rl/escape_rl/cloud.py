"""Logic of the training and twin Jobs (009b-R13 to R15): which traps are read, what is uploaded, what passes.

Toolbox (D-19): the store is injected (`escape_rl.object_store`); no training, no environment, no network here.
"""
import hashlib
import json
import math
import os
import re
from typing import List, Optional, Tuple

from envs.split import is_heldout

TRAP_BUCKET = 'traps'
POLICY_BUCKET = 'policies'
WEIGHTS_NAME = 'escape_policy.json'
MAX_TRAP_BYTES = 64 * 1024    # 200 obstacles and a 1000-character description take about 20 KB
MIN_GOLDEN_ROWS = 200         # 008-R12: parity on fewer rows does not count
_RUN_ID = re.compile(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}')     # the rule of the approval dashboard and render-job.sh


class JobError(RuntimeError):
    """A Job that cannot do its work; the message says why."""


def require_run_id(run_id: Optional[str]) -> str:
    if not run_id or not _RUN_ID.fullmatch(run_id):
        raise JobError('RUN_ID %r is missing or invalid' % (run_id,))
    return run_id


def candidate_key(run_id: str, name: str) -> str:
    return 'candidates/%s/%s' % (require_run_id(run_id), name)


def cpu_budget(cpu_max_text: Optional[str], host_cpus: int) -> int:
    """Worker count from a cgroup v2 `cpu.max` (`<quota> <period>` or `max <period>`); at least 1."""
    fields = (cpu_max_text or '').split()
    if len(fields) == 2 and fields[0] != 'max':
        return max(1, min(host_cpus, int(fields[0]) // int(fields[1])))
    return max(1, min(host_cpus, 4))                           # no limit visible: do not take the whole machine


def read_cpu_budget(path: str = '/sys/fs/cgroup/cpu.max') -> int:
    try:
        with open(path) as f:
            text = f.read()
    except OSError:
        text = None
    return cpu_budget(text, len(os.sched_getaffinity(0)))


def es_minutes(configured_min: float, total_min: float, elapsed_s: float) -> float:
    """Time cap of the strategy: what the job's total budget leaves after the stages already run, never more than
    configured. Zero still validates and exports the PPO policy, so the Job ends with a candidate."""
    return max(0.0, min(configured_min, total_min - elapsed_s / 60.0))


def fetch_traps(store, heldout: bool, max_traps: int) -> Tuple[List[dict], dict]:
    """The train or the held-out traps. The split is decided from the object name, so a trap of the other side is never
    downloaded (009b-R13); a document whose `trap_id` differs from its name is dropped, or it could cross the split."""
    counts = {'listed': 0, 'selected': 0, 'unreadable': 0, 'too_large': 0, 'over_limit': 0}
    docs = []
    for key in store.list_keys(TRAP_BUCKET):
        if not key.endswith('.json'):
            continue
        counts['listed'] += 1
        trap_id = key.rsplit('/', 1)[-1][:-len('.json')]
        if is_heldout(trap_id) != heldout:
            continue
        if len(docs) >= max_traps:
            counts['over_limit'] += 1
            continue
        data = store.get(TRAP_BUCKET, key, limit=MAX_TRAP_BYTES + 1)
        if data is not None and len(data) > MAX_TRAP_BYTES:
            counts['too_large'] += 1
            continue
        doc = _json_object(data)
        if doc is None or doc.get('trap_id') != trap_id:
            counts['unreadable'] += 1
            continue
        docs.append(doc)
        counts['selected'] += 1
    return docs, counts


def _json_object(data: Optional[bytes]) -> Optional[dict]:
    try:
        doc = json.loads(data.decode('utf-8'))
    except (AttributeError, UnicodeDecodeError, ValueError, RecursionError):
        return None
    return doc if isinstance(doc, dict) else None


def compact_trap(doc: dict) -> dict:
    """The fields of a trap that the environment reads; this is what goes into the run's env config and its hash."""
    return {k: doc[k] for k in ('schema', 'trap_id', 'class_hint', 'obstacles') if k in doc}


def trap_set_sha256(docs: List[dict]) -> str:
    blob = json.dumps([compact_trap(d) for d in docs], sort_keys=True).encode()
    return hashlib.sha256(blob).hexdigest()


def strict_json(value) -> bytes:
    """Strict JSON bytes: NaN and infinity (empty groups) become null."""
    def finite(v):
        if isinstance(v, float):
            return v if math.isfinite(v) else None
        if isinstance(v, dict):
            return {k: finite(x) for k, x in v.items()}
        if isinstance(v, (list, tuple)):
            return [finite(x) for x in v]
        return v
    return json.dumps(finite(value), sort_keys=True, indent=1, allow_nan=False).encode()


def require_new_run_id(store, run_id: str) -> None:
    """A candidate is never overwritten: an eval.json or an approval must keep meaning the same weights."""
    if store.get(POLICY_BUCKET, candidate_key(run_id, WEIGHTS_NAME)) is not None:
        raise JobError('candidate %s already exists: use a new RUN_ID' % run_id)


def upload_candidate(store, run_id: str, weights: bytes, golden: bytes, train_doc: dict) -> str:
    """Writes the candidate of 009b-R14 plus `golden.json` (the twin needs it for the parity part of 008-R23).
    The weights go last, so their presence means a complete candidate. Returns the sha256."""
    require_new_run_id(store, run_id)
    digest = hashlib.sha256(weights).hexdigest()
    store.delete(POLICY_BUCKET, candidate_key(run_id, 'eval.json'))        # never pair an old verdict with new weights
    for name, data in ((WEIGHTS_NAME + '.sha256', ('%s  %s\n' % (digest, WEIGHTS_NAME)).encode()),
                       ('golden.json', golden), ('train.json', strict_json(train_doc)), (WEIGHTS_NAME, weights)):
        store.put(POLICY_BUCKET, candidate_key(run_id, name), data)
    return digest


def download_candidate(store, run_id: str, directory) -> None:
    """Puts the weights, sidecar and golden vectors of a candidate into `directory`."""
    for name, required in ((WEIGHTS_NAME, True), (WEIGHTS_NAME + '.sha256', True), ('golden.json', False)):
        data = store.get(POLICY_BUCKET, candidate_key(run_id, name))
        if data is None and required:
            raise JobError('candidate %s has no %s' % (run_id, name))
        if data is not None:
            (directory / name).write_bytes(data)


def require_golden_rows(parity: dict) -> dict:
    """A parity result that is `ok` only when it also covers `MIN_GOLDEN_ROWS` rows."""
    if parity.get('ok') and parity.get('rows', 0) < MIN_GOLDEN_ROWS:
        return {**parity, 'ok': False, 'error': 'fewer than %d golden rows' % MIN_GOLDEN_ROWS}
    return parity


def verdict(strategies: dict, parity_ok: Optional[bool]) -> Tuple[bool, List[str]]:
    """The 008-R23 rule on the held-out traps (D-33): policy phase against the script's primary phase on the same
    episodes, success rate and `free_after` rate not below, and the 008-R13 parity. Returns (pass, reasons against)."""
    policy, script = strategies.get('policy'), strategies.get('script_primary')
    if not policy or not script or not policy.get('n') or not script.get('n'):
        return False, ['no held-out episodes were evaluated']
    reasons = ['%s %.3f is below script_primary %.3f' % (key, policy[key], script[key])
               for key in ('success_rate', 'free_after_rate') if not policy[key] >= script[key]]
    if parity_ok is not True:
        reasons.append('parity was not checked' if parity_ok is None else 'parity failed')
    return not reasons, reasons


def episodes_per_trap(n_traps: int, target_episodes: int, cap: int) -> int:
    """Enough repeats (noise, lag and gains drawn per seed) to reach `target_episodes`, at most `cap` per trap."""
    return 0 if n_traps == 0 else max(1, min(cap, math.ceil(target_episodes / n_traps)))
