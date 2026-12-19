"""sim/env.py FootholdEnv: spaces, the true-height grid, and that an episode runs and ends."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

pytest.importorskip("gymnasium")

from sim.env import MAX_OFFSET, FootholdEnv, ground  # noqa: E402
from sim.footholds import TerrainHeight  # noqa: E402


def test_grid_matches_ray_truth():
    g, t = ground("stones", 0), TerrainHeight("stones", 0)
    rng = np.random.default_rng(0)
    pts = rng.uniform([0.0, -0.4], [1.5, 0.4], (200, 2))
    err = np.array([g(*p) - t(*p) for p in pts])
    assert np.mean(np.abs(err) < 1e-6) > 0.9          # nearest 5 mm cell: off only right at edges


def test_reset_step_spaces():
    env = FootholdEnv(worlds=("stones",), seeds=(0,), speeds=(0.1,))
    obs, _ = env.reset(seed=0)
    assert env.observation_space.contains(obs)
    obs, r, term, trunc, info = env.step(env.action_space.sample())
    assert obs.shape == env.observation_space.shape and np.isfinite(obs).all() and np.isfinite(r)


def test_actions_move_footholds():
    env = FootholdEnv(worlds=("flat",), seeds=(0,), speeds=(0.1,))
    env.reset(seed=0)
    a = np.tile([1.0, 0.0], 6) * 0.5
    for _ in range(20):                   # until a leg has a swing still to plan
        env.step(np.zeros(12))
        plan = env._make_plan(a)
        if plan.footholds:
            break
    to_world = env.fr[0]
    assert plan.footholds
    for leg, f in plan.footholds.items():
        p = to_world(np.array([f.x, f.y, f.z]))
        assert np.hypot(*(p[:2] - env.centre[leg] - [0.5 * MAX_OFFSET, 0.0])) < 0.01


def test_episode_ends():
    env = FootholdEnv(worlds=("flat",), seeds=(0,), speeds=(0.15,))
    env.reset(seed=0)
    for _ in range(400):
        _, _, term, trunc, info = env.step(np.zeros(12))
        if term or trunc:
            break
    assert info["outcome"] == "crossed"


def test_curriculum_moves_up_after_crossing():
    env = FootholdEnv(worlds=("flat",), seeds=(0,), curriculum=(0.1, 0.15))
    env.reset(seed=0)
    assert env.vx == 0.1
    for _ in range(400):
        _, _, term, trunc, info = env.step(np.zeros(12))
        if term or trunc:
            break
    assert info["outcome"] == "crossed" and env.level == 1
    env.reset()
    assert env.vx == 0.15
