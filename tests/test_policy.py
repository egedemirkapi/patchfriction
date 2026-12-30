import sys
from pathlib import Path

import pytest

pytest.importorskip("torch")
sys.path.insert(0, str(Path(__file__).parents[1] / "experiments"))

import policy


def test_train_save_load_and_evaluate(tmp_path):
    out = tmp_path / "corners-0.pt"
    policy.train("corners", 0, out, steps=policy.ENVS * policy.ROLLOUT)
    agent = policy.load(out)
    closed = policy.evaluate(agent, "corners", episodes=2)
    # replaying a policy's own actions where it chose them changes nothing
    assert policy.evaluate(agent, "corners", episodes=2, blind_from="corners") == closed


def test_table_averages_over_seeds():
    results = {"a/corners-0.pt": {"even": (0.5, 1.0, 2.0)},
               "a/corners-1.pt": {"even": (0.7, 3.0, 4.0)}}
    assert "| corners | even | 60 (50, 70) | 2.0 | 3.0 |" in policy.table(results)
