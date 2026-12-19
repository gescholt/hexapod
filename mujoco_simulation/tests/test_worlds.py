"""Terrain worlds compile, keep the start clear, and the playground spokes don't overlap."""
import sys
from itertools import combinations
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from sim.worlds import PLAYGROUND_R, WORLD_CLEAR, WORLDS, build  # noqa: E402


def corners(f):
    hx, hy = f.size[0], (f.size[0] if f.kind == "cylinder" else f.size[1])
    c, s = np.cos(f.yaw), np.sin(f.yaw)
    loc = np.array([[hx, hy], [hx, -hy], [-hx, hy], [-hx, -hy]])
    return np.asarray(f.pos) + loc @ np.array([[c, s], [-s, c]])


def inside(p, f):
    hx, hy = f.size[0], (f.size[0] if f.kind == "cylinder" else f.size[1])
    c, s = np.cos(f.yaw), np.sin(f.yaw)
    d = p - np.asarray(f.pos)
    lx, ly = d @ np.array([c, s]), d @ np.array([-s, c])
    return (np.abs(lx) < hx) & (np.abs(ly) < hy)


@pytest.mark.parametrize("world", list(WORLDS))
def test_world_compiles_and_start_is_clear(world):
    m, feats = build(world)
    assert m.nkey >= 1
    for f in feats:
        assert np.linalg.norm(corners(f), axis=1).min() > WORLD_CLEAR - 0.01, f.name


def test_playground_spokes_do_not_overlap():
    _, feats = build("playground")
    spoke = {f.name: round(np.degrees(np.arctan2(f.pos[1], f.pos[0])) / 45) % 8 for f in feats}
    assert len(set(spoke.values())) == 8
    for a, b in combinations(feats, 2):
        if spoke[a.name] != spoke[b.name]:
            assert not (inside(corners(a), b).any() or inside(corners(b), a).any()), (a.name, b.name)
    assert min(np.linalg.norm(corners(f), axis=1).min() for f in feats) > PLAYGROUND_R - 0.01


def test_seed_changes_random_layout_only():
    a = [f.pos for f in build("stones", 0)[1]]
    b = [f.pos for f in build("stones", 1)[1]]
    assert a != b
    assert [f.pos for f in build("stairs", 0)[1]] == [f.pos for f in build("stairs", 1)[1]]
