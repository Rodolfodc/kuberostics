"""008-R11: the optional entropy schedule of train.py (recorded in the train config, so it changes the config hash)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from train import EntropyAnneal  # noqa: E402


def test_value_goes_linearly_from_start_to_end_and_stays_there():
    anneal = EntropyAnneal(0.01, -0.01, 1000)
    assert anneal.value_at(0) == pytest.approx(0.01)
    assert anneal.value_at(500) == pytest.approx(0.0)
    assert anneal.value_at(1000) == pytest.approx(-0.01)
    assert anneal.value_at(5000) == pytest.approx(-0.01)
