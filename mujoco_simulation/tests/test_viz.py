"""Overlays (sim/viz.py) without rendering: colour scale, map surface tiles, support state."""
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.terrain import TerrainMap  # noqa: E402
from sim.scene import Scene, model  # noqa: E402
from sim.viz import (CONF_RGB, CONTACT_RGBA, EDGE_RGB, LATCH_RGBA, FeetView, MapSurface, SupportView,  # noqa: E402
                     Trail, confidence_rgb)


def test_confidence_colours_span_the_scale():
    c = confidence_rgb(np.array([0.0005, 0.001, 0.03, 0.1]), 0.03)
    assert np.allclose(c[0], CONF_RGB[0]) and np.allclose(c[1], CONF_RGB[0])
    assert np.allclose(c[2], CONF_RGB[-1]) and np.allclose(c[3], CONF_RGB[-1])


def test_map_surface_tiles_and_edges():
    M = TerrainMap(cell=0.01)
    X, Y = np.meshgrid(np.arange(0.0, 0.4, 0.0025), np.arange(-0.2, 0.2, 0.0025))
    Z = np.where((X > 0.2) & (X < 0.3) & (np.abs(Y) < 0.05), 0.03, 0.0)         # a block on the floor
    M.insert(np.column_stack([X.ravel(), Y.ravel(), Z.ravel()]), t=0.0, origin=np.array([0.0, 0.0, 0.15]))
    s = MapSurface(radius=0.3)
    s.update(M, np.array([0.2, 0.0, 0.0]), 0.025, 0.004)
    assert len(s.pos) > 300
    top = (np.abs(s.pos[:, 0] - 0.25) < 0.015) & (np.abs(s.pos[:, 1]) < 0.015)
    assert top.any() and np.allclose(s.pos[top, 2], 0.03)                         # block top at its height
    grey = np.all(np.isclose(s.rgba[:, :3], EDGE_RGB), axis=1)
    assert grey.any() and not grey[top].any()                                     # edges outline, top is not grey
    far = np.hypot(s.pos[:, 0] - 0.05, s.pos[:, 1]) < 0.03
    assert not grey[far].any()                                                    # open floor is not grey
    key = s.key
    s.update(M, np.array([0.21, 0.0, 0.0]), 0.025, 0.004)
    assert s.key == key                                                           # 1 cm move: cached


def test_support_standing():
    m = model(Scene())
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    for _ in range(200):
        mujoco.mj_step(m, d)
    feet, com, mg = SupportView(m).state(d)
    assert len(feet) == 6 and mg > 0.05                                           # six feet, centre well inside


def test_trail_spacing_and_length():
    t = Trail((0, 0, 1, 1), step=0.01, maxlen=5)
    for x in np.arange(0, 0.1, 0.002):
        t.add((x, 0.0, 0.2))
    assert len(t.pts) == 5                                                        # oldest dropped
    assert np.all(np.diff([p[0] for p in t.pts]) >= 0.01 - 1e-9)
    t.clear()
    assert t.pts == []


def test_feet_view_colours_and_latch_rims():
    m = model(Scene())
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    mujoco.mj_forward(m, d)
    scn = mujoco.MjvScene(m, 100)
    states = FeetView(m).draw(scn, d, states=[0, 1, 2, 3, 4, 5], latched={3, 5})
    assert list(states) == [0, 1, 2, 3, 4, 5] and scn.ngeom == 8                  # 6 discs + 2 rims
    rgba = [tuple(np.round(scn.geoms[k].rgba, 3)) for k in range(scn.ngeom)]
    assert rgba.count(tuple(np.round(LATCH_RGBA, 3))) == 2
    assert tuple(np.round(CONTACT_RGBA[2], 3)) in rgba
