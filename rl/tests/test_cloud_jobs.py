"""009b-R13 to R15: what the training and twin Jobs read, upload and let pass. A directory stands in for MinIO."""
import hashlib
import json
import sys
from pathlib import Path

import pytest

from envs.split import is_heldout
from escape_rl import cloud
from escape_rl.object_store import DirectoryStore

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import train_job  # noqa: E402
import twin_job  # noqa: E402

SYNTHETIC = Path(__file__).resolve().parents[2] / 'src' / 'vacuum_coverage' / 'test' / 'data' / 'synthetic_policy.json'


def ids(heldout, n):
    return [i for i in ('stuck_%032x' % k for k in range(500)) if is_heldout(i) == heldout][:n]


def put_trap(store, trap_id, x=0.22, doc_id=None, hint='wall'):
    doc = {'schema': 'vacuum-trap/1', 'trap_id': doc_id or trap_id, 'class_hint': hint,
           'obstacles': [{'type': 'segment', 'x1': x, 'y1': -1.0, 'x2': x, 'y2': 1.0}]}
    store.put('traps', 'stuck/%s.json' % trap_id, json.dumps(doc).encode())


class SpyStore(DirectoryStore):
    def __init__(self, root):
        super().__init__(root)
        self.read, self.written = [], []

    def get(self, bucket, key, limit=None):
        self.read.append((bucket, key))
        return super().get(bucket, key, limit)

    def put(self, bucket, key, data):
        self.written.append(key)
        super().put(bucket, key, data)


@pytest.fixture
def store(tmp_path):
    return SpyStore(tmp_path / 's3')


def test_training_never_reads_a_heldout_trap(store):                     # 009b-R13
    train, held = ids(False, 3), ids(True, 3)
    for i in train + held:
        put_trap(store, i)
    docs, counts = cloud.fetch_traps(store, heldout=False, max_traps=10)
    assert [d['trap_id'] for d in docs] == train
    assert not [k for _, k in store.read if k.split('/')[-1][:-5] in held]
    assert counts['listed'] == 6 and counts['selected'] == 3


def test_a_document_cannot_cross_the_split_under_another_name(store):    # 009b-R13
    put_trap(store, ids(False, 1)[0], doc_id=ids(True, 1)[0])
    docs, counts = cloud.fetch_traps(store, heldout=False, max_traps=10)
    assert docs == [] and counts['unreadable'] == 1


def test_upload_writes_weights_last_drops_old_verdict_and_never_overwrites(store):     # 009b-R14
    store.put('policies', 'candidates/run1/eval.json', b'{"pass": true}')
    digest = cloud.upload_candidate(store, 'run1', b'{"w": 1}', b'{}', {'val': float('nan')})
    assert store.written[-1] == 'candidates/run1/escape_policy.json'
    assert store.get('policies', 'candidates/run1/eval.json') is None
    sidecar = store.get('policies', 'candidates/run1/escape_policy.json.sha256').decode().split()
    assert sidecar == [digest, 'escape_policy.json'] and digest == hashlib.sha256(b'{"w": 1}').hexdigest()
    assert json.loads(store.get('policies', 'candidates/run1/train.json')) == {'val': None}
    with pytest.raises(cloud.JobError):
        cloud.upload_candidate(store, 'run1', b'other', b'{}', {})
    assert not [k for k in store.written if k.startswith('approved/')]


@pytest.mark.parametrize('bad', [None, '', '../x', 'a/b'])
def test_run_id_follows_the_dashboard_rule(bad):
    with pytest.raises(cloud.JobError):
        cloud.require_run_id(bad)


def test_cpu_budget_follows_the_cgroup_limit():
    assert cloud.cpu_budget('400000 100000', 32) == 4
    assert cloud.cpu_budget('50000 100000', 32) == 1
    assert cloud.cpu_budget('max 100000', 32) == 4
    assert cloud.cpu_budget(None, 2) == 2


def test_strategy_gets_only_the_time_ppo_leaves():                       # 009b-R14
    assert cloud.es_minutes(150, 330, 60 * 60) == 150
    assert cloud.es_minutes(150, 330, 250 * 60) == 80
    assert cloud.es_minutes(150, 330, 400 * 60) == 0


def test_verdict_is_the_r23_rule():                                      # 009b-R15, 008-R23
    def stats(success, free):
        return {'n': 10, 'success_rate': success, 'free_after_rate': free}
    script = stats(0.6, 0.1)
    assert cloud.verdict({'policy': stats(0.6, 0.1), 'script_primary': script}, True) == (True, [])
    for policy, par in ((stats(0.5, 0.1), True), (stats(0.9, 0.05), True), (stats(0.9, 0.5), False), (stats(0.9, 0.5), None)):
        passed, reasons = cloud.verdict({'policy': policy, 'script_primary': script}, par)
        assert not passed and len(reasons) == 1
    assert cloud.verdict({}, True)[0] is False


def test_training_stages_get_the_traps_and_the_budget(store, tmp_path):  # 009b-R14
    """The two training scripts are replaced: what they are asked to do, and what happens to their output."""
    train_ids, held = ids(False, 2), ids(True, 2)
    for i in train_ids + held:
        put_trap(store, i)
    calls, configs = [], {}

    def fake_run(argv, runs_dir):
        import yaml
        calls.append(argv)
        cfg = yaml.safe_load(Path(argv[2]).read_text())
        configs[argv[0]] = (cfg, yaml.safe_load(Path(cfg['env_config']).read_text()))
        run = runs_dir / ('20261201-000000_%s_s1_abcdef' % cfg['name'])
        run.mkdir(parents=True)
        (run / 'weights.json').write_text(json.dumps({'config_hash': 'abc'}))
        (run / 'golden.json').write_text('{}')
        (run / 'summary.json').write_text(json.dumps({'parity': {'ok': True, 'rows': 300}, 'generations': 3, 'best_val': {}}))

    env = {'RUN_ID': 'run1', 'RL_RUNS_DIR': str(tmp_path / 'runs'), 'RL_GIT_SHA': 'deadbeef'}
    argv = ['--timesteps', '4096', '--generations', '3', '--max-minutes', '1', '--workers', '2']
    assert train_job.main(argv, env, store, fake_run) == 0
    assert [c[0] for c in calls] == ['train.py', 'train_es.py']
    assert calls[1][-1] == '20261201-000000_cloud_ppo_s1_abcdef'          # the strategy starts from this PPO run
    ppo, env_cfg = configs['train.py']
    es_cfg = configs['train_es.py'][0]
    assert sorted(t['trap_id'] for t in env_cfg['traps']) == train_ids
    assert ppo['total_timesteps'] == 4096 and es_cfg['es']['generations'] == 3 and es_cfg['workers'] == 2
    assert es_cfg['robot_overrides'] == ppo['robot_overrides']
    train_doc = json.loads(store.get('policies', 'candidates/run1/train.json'))
    assert train_doc['git_sha'] == 'deadbeef' and train_doc['traps']['usable'] == 2
    assert sorted(train_doc['traps']['ids']) == train_ids


def test_training_without_a_usable_trap_fails(store, tmp_path):
    put_trap(store, ids(True, 1)[0])
    with pytest.raises(cloud.JobError, match='no usable train trap'):
        train_job.main([], {'RUN_ID': 'run1', 'RL_RUNS_DIR': str(tmp_path)}, store, lambda *a: pytest.fail('trained'))


def put_candidate(store):
    weights = SYNTHETIC.read_bytes()
    store.put('policies', 'candidates/run1/escape_policy.json', weights)
    store.put('policies', 'candidates/run1/escape_policy.json.sha256', hashlib.sha256(weights).hexdigest().encode())


def run_twin(store):
    twin_job.main(['--target-episodes', '4', '--workers', '1'], {'RUN_ID': 'run1'}, store)
    raw = store.get('policies', 'candidates/run1/eval.json')
    return json.loads(raw, parse_constant=lambda c: pytest.fail('not strict JSON: ' + c))


def test_twin_evaluates_heldout_traps_only_and_reports(store):           # 009b-R15
    for i in ids(False, 2) + ids(True, 2):
        put_trap(store, i)
    put_candidate(store)
    doc = run_twin(store)
    assert doc['heldout_traps']['usable'] == 2 and doc['episodes_per_trap'] == 2
    assert sorted(doc['heldout_traps']['ids']) == ids(True, 2)
    assert not [k for _, k in store.read if k.split('/')[-1][:-5] in ids(False, 2)]
    assert set(doc['strategies']) == set(twin_job.STRATEGIES)
    assert doc['robot_overrides'] == {'footprint_offset_x_m': 0.0}       # the world of the training base config
    assert all(s['n'] == 4 for s in doc['strategies'].values())
    assert doc['pass'] is False and 'parity was not checked' in doc['reasons']     # no golden.json was uploaded
    assert len(json.dumps(doc)) < 256 * 1024                              # the dashboard's size cap


def test_twin_does_not_pass_without_heldout_traps(store):                # 009b-R15
    put_candidate(store)
    doc = run_twin(store)
    assert doc['pass'] is False and doc['reasons'][0] == 'no held-out episodes were evaluated'


def test_twin_refuses_weights_that_differ_from_the_sidecar(store):
    put_candidate(store)
    store.put('policies', 'candidates/run1/escape_policy.json.sha256', b'0' * 64)
    with pytest.raises(cloud.JobError, match='rejected'):
        run_twin(store)


def test_an_oversized_trap_is_not_read_in_full(store):                   # 009b-R13
    trap_id = ids(False, 1)[0]
    store.put('traps', 'stuck/%s.json' % trap_id, b' ' * (cloud.MAX_TRAP_BYTES + 100))
    docs, counts = cloud.fetch_traps(store, heldout=False, max_traps=10)
    assert docs == [] and counts['too_large'] == 1
    assert len(store.get('traps', 'stuck/%s.json' % trap_id, limit=10)) == 10


def test_free_form_class_hints_are_normalised_in_the_report(store):      # 009b-R15
    held = ids(True, 4)
    for trap_id, hint in zip(held, (['x'], None, 'x' * 30000, 'corner')):
        put_trap(store, trap_id, hint=hint)
    put_candidate(store)
    doc = run_twin(store)
    assert doc['heldout_traps']['usable'] == 4
    assert set(doc['by_class_hint']) == {'corner', 'unknown'}
    assert len(store.get('policies', 'candidates/run1/eval.json')) < 256 * 1024


def put_synthetic_golden(store, rows=None):
    """The committed synthetic golden file, in the form the export writes it (`argmax` and top-2 `margin`)."""
    source = json.loads((SYNTHETIC.parent / 'golden.json').read_text())['rows'][:rows]
    converted = []
    for r in source:
        top = sorted(r['logits'])
        converted.append({'obs': r['obs'], 'logits': r['logits'], 'argmax': r['action'], 'margin': top[-1] - top[-2]})
    store.put('policies', 'candidates/run1/golden.json', json.dumps({'rows': converted}).encode())


@pytest.mark.parametrize('rows, passes', [(None, True), (199, False)])
def test_twin_passes_only_with_parity_on_enough_golden_rows(store, monkeypatch, rows, passes):   # 009b-R15, 008-R12
    """The policy is made to behave as the script's primary phase, so the verdict depends on the parity alone."""
    real = twin_job.run_strategy
    monkeypatch.setattr(twin_job, 'run_strategy', lambda name, *a: real('script_primary' if name == 'policy' else name, *a))
    for trap_id in ids(True, 2):
        put_trap(store, trap_id)
    put_candidate(store)
    put_synthetic_golden(store, rows)
    doc = run_twin(store)
    assert doc['pass'] is passes and doc['parity']['ok'] is passes
    assert doc['reasons'] == ([] if passes else ['parity failed'])
    assert doc['parity']['rows'] == (rows or 240)
