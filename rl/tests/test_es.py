"""008-R11, R13: the evolution strategy that tunes the argmax policy."""
import sys
from pathlib import Path

import numpy as np
import pytest

from escape_rl import es

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from train_es import draw_seeds  # noqa: E402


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
