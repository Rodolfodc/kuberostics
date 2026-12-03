"""008-R11, R13: the evolution strategy that tunes the argmax policy."""
import sys
from pathlib import Path

import numpy as np
import pytest

from escape_rl import es

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from train_es import draw_seeds, finished  # noqa: E402
from vacuum_coverage.core.escape_policy import (ACTION_TABLE_VERSION, N_ACTIONS, N_OBS, N_SECTORS, OBS_VERSION,  # noqa: E402
                                                RANGE_CAP_M, WEIGHTS_FORMAT, PolicyInference)


def test_flatten_round_trip_and_wrong_size():
    layers = [(np.arange(6.0).reshape(2, 3), np.ones(2)), (np.eye(2), np.zeros(2))]
    vector, shapes = es.flatten(layers)
    for (w, b), (w2, b2) in zip(layers, es.unflatten(vector, shapes)):
        assert np.allclose(w, w2) and np.allclose(b, b2)
    with pytest.raises(ValueError):
        es.unflatten(vector[:-1], shapes)


def test_greedy_action_takes_the_lowest_index_on_ties():
    layers = [(np.zeros((2, 3)), np.zeros(2)), (np.zeros((4, 2)), np.array([0.0, 1.0, 1.0, 0.0]))]
    assert es.greedy_action(layers, np.ones(3)) == 1


def test_equal_scores_share_a_rank():
    assert np.allclose(es.centred_ranks(np.array([1.0, 1.0, 1.0])), 0.0)
    assert np.allclose(es.centred_ranks(np.array([3.0, 1.0, 2.0])), [0.5, -0.5, 0.0])


def test_strategy_climbs_a_simple_hill():
    target = np.array([1.0, -2.0, 0.5], dtype=np.float32)
    strategy = es.EvolutionStrategy(np.zeros(3), 0.1, 0.05, 16, np.random.default_rng(0))
    for _ in range(200):
        strategy.tell([-float(np.sum((c - target) ** 2)) for c in strategy.ask()])
    assert np.linalg.norm(strategy.theta - target) < 0.2


def test_training_seeds_follow_the_class_weights():
    classes = ['corner', 'leg', 'gap', 'wall']
    seeds = draw_seeds(np.random.default_rng(0), (0, 9999), classes, {'corner': 1, 'leg': 3, 'gap': 3, 'wall': 1}, 80)
    assert len(seeds) == 80 and all(0 <= s <= 9999 for s in seeds)
    assert [sum(1 for s in seeds if s % 4 == i) for i in range(4)] == [10, 30, 30, 10]


def test_greedy_action_equals_policy_inference_act():
    """The strategy scores exactly the action the robot would take with the same weights (008-R13)."""
    rng = np.random.default_rng(0)
    sizes = [(64, N_OBS), (64, 64), (N_ACTIONS, 64)]
    layers = [(rng.normal(0, 0.5, s).astype(np.float32), rng.normal(0, 0.5, s[0]).astype(np.float32)) for s in sizes]
    document = {'format': WEIGHTS_FORMAT, 'obs_version': OBS_VERSION, 'n_obs': N_OBS, 'n_actions': N_ACTIONS,
                'action_table_version': ACTION_TABLE_VERSION, 'n_sectors': N_SECTORS, 'range_cap_m': RANGE_CAP_M,
                'run_id': 'unit', 'layers': [{'W': w.tolist(), 'b': b.tolist(),
                                              'activation': 'linear' if i == len(layers) - 1 else 'tanh'}
                                             for i, (w, b) in enumerate(layers)]}
    policy = PolicyInference()
    ok, reason = policy.load_dict(document)
    assert ok, reason
    observations = rng.random((500, N_OBS)).astype(np.float32)
    actions = [es.greedy_action(layers, o) for o in observations]
    assert actions == [policy.act(o) for o in observations]
    assert len(set(actions)) > 1


def test_run_ends_on_the_generation_count_or_on_the_time_cap():
    capped = {'generations': 100, 'max_minutes': 1}
    assert not finished(99, 59.0, capped)
    assert finished(100, 0.0, capped) and finished(5, 60.0, capped)
    assert not finished(99, 1e9, {'generations': 100, 'max_minutes': None})


def test_scoring_stops_inside_a_generation_when_the_deadline_has_passed(monkeypatch):
    """008-R11: the time cap is effective between episodes, not only between generations."""
    import train_es
    ran = []
    monkeypatch.setattr(train_es, '_WORKER', {'envs': {'train': type('E', (), {'robot': type('R', (), {'primary_budget_s': 10.0})()})()},
                                              'shapes': None})
    monkeypatch.setattr(train_es.es, 'unflatten', lambda vector, shapes: None)
    monkeypatch.setattr(train_es, 'run_episode', lambda env, layers, seed: ran.append(seed) or (True, 5.0, 'wall'))
    now = [100.0]
    monkeypatch.setattr(train_es.time, 'time', lambda: now[0])

    assert train_es._score((None, [1, 2, 3], 0.5, None)) == pytest.approx(1.25)       # no cap: unchanged
    assert train_es._score((None, [1, 2, 3], 0.5, 200.0)) == pytest.approx(1.25)      # cap in the future: unchanged
    ran.clear()
    assert train_es._score((None, [1, 2, 3], 0.5, 100.0)) is None                      # cap reached: nothing runs
    assert ran == []


def test_a_generation_with_an_abandoned_candidate_is_dropped_whole():
    from train_es import complete_scores
    assert complete_scores([0.5, 1.0]) == [0.5, 1.0]
    assert complete_scores([0.5, None, 1.0]) is None
    assert complete_scores([]) == []
