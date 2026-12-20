"""Terrain map with memory (hexapod/terrain.py), depth noise (sim/sensors.py) and the
planner on unknown ground (sim/footholds.py). No simulation except the noise model."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.terrain import HeightQueries, TerrainMap  # noqa: E402
from sim.footholds import FootholdPlanner  # noqa: E402
from sim.sensors import DepthNoise  # noqa: E402


def patch(x0, x1, y0, y1, z, step=0.0025):
    X, Y = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.column_stack([X.ravel(), Y.ravel(), np.full(X.size, z)])


def test_exact_sources_have_zero_sigma():
    assert HeightQueries().sigma(0.0, 0.0) == 0.0


def test_unknown_is_nan_and_not_flat():
    m = TerrainMap()
    assert np.isnan(m(0.1, 0.1))
    assert m.edge(0.1, 0.1, 0.02) == np.inf
    assert np.isnan(m.path_max((0, 0), (0.2, 0), 0.02))


def test_insert_higher_replaces_lower_heals():
    m = TerrainMap(cell=0.01)
    m.insert(patch(0, 0.2, -0.1, 0.1, 0.03), t=0.0)
    assert abs(m(0.1, 0.0) - 0.03) < 1e-9
    assert m.edge(0.1, 0.0, 0.025) == 0.0
    # something higher appears (or a leg leaked into one frame): it replaces the cell at once
    m.insert(patch(0.1, 0.11, 0.0, 0.01, 0.08), t=0.2)
    assert abs(m(0.105, 0.005) - 0.08) < 1e-9
    # one lower reading does not dig a hole; repeated ones heal the cell
    m.insert(patch(0.1, 0.11, 0.0, 0.01, 0.03), t=0.4)
    assert abs(m(0.105, 0.005) - 0.08) < 1e-9
    for k in range(3):
        m.insert(patch(0.1, 0.11, 0.0, 0.01, 0.03), t=0.6 + 0.2 * k)
    assert abs(m(0.105, 0.005) - 0.03) < 0.002


def test_close_looks_outweigh_far_ones():
    """A far look carries more pose error; it must not drag a close-up height away."""
    m = TerrainMap(cell=0.01)
    cell = patch(0.5, 0.51, 0.0, 0.01, 0.0, step=0.001)
    m.insert(cell, t=0.0, origin=np.array([0.3, 0.0, 0.25]))             # 0.2 m away
    far = cell.copy()
    far[:, 2] = 0.012                                                      # 12 mm off (1 deg at 0.7 m)
    m.insert(far, t=0.2, origin=np.array([-0.2, 0.0, 0.25]))              # 0.7 m away
    assert abs(m(0.505, 0.005)) < 0.003
    assert m.sigma(0.505, 0.005) < 0.004


def test_old_cells_become_unknown():
    m = TerrainMap(cell=0.01, process=1e-4, max_sigma=0.03)
    m.insert(patch(0, 0.05, 0, 0.05, 0.0), t=0.0)
    m.insert(patch(1.0, 1.05, 0, 0.05, 0.0), t=5.0)          # elsewhere, later
    assert np.isfinite(m(1.02, 0.02))
    assert np.isfinite(m(0.02, 0.02))
    m.insert(patch(1.0, 1.05, 0, 0.05, 0.0), t=10.0)         # 10 s: sigma ~ sqrt(1e-3) > 0.03
    assert np.isnan(m(0.02, 0.02))


def test_sparse_cells_keep_old_value():
    m = TerrainMap(cell=0.01, min_points=3)
    m.insert(patch(0, 0.05, 0, 0.05, 0.02))
    m.insert(np.array([[0.025, 0.025, 0.09], [0.026, 0.026, 0.09]]))     # 2 points: too few
    assert abs(m(0.025, 0.025) - 0.02) < 1e-9


def test_quantile_resists_outliers():
    rng = np.random.default_rng(0)
    pts = patch(0, 0.01, 0, 0.01, 0.0, step=0.001)      # 100 points in one cell
    pts[:, 2] += rng.normal(0, 0.002, len(pts))
    hi, med = TerrainMap(cell=0.01), TerrainMap(cell=0.01, quantile=0.5)
    hi.insert(pts), med.insert(pts)
    assert hi(0.005, 0.005) > 0.004            # the max of 100 noisy points sits ~2.5 sigma high
    assert abs(med(0.005, 0.005)) < 0.0015


def test_edges_and_path():
    m = TerrainMap(cell=0.01)
    m.insert(patch(-0.2, 0.4, -0.2, 0.2, 0.0))
    m.insert(patch(0.1, 0.2, -0.05, 0.05, 0.04))    # a 40 mm block
    assert m.edge(0.15, 0.0, 0.025) == 0.0          # on top, inside
    assert abs(m.edge(0.105, 0.0, 0.025) - 0.04) < 1e-9
    assert abs(m.path_max((0.0, 0.0), (0.3, 0.0), 0.02) - 0.04) < 1e-9


def test_planner_never_picks_unknown_ground():
    m = TerrainMap(cell=0.01)
    m.insert(patch(0.0, 0.2, -0.2, 0.2, 0.0))        # known only for x < 0.2
    p = FootholdPlanner(m)
    xy, z, flat = p.choose(np.array([0.1, 0.0]), 0.0)
    assert flat and abs(z) < 1e-9
    xy, z, flat = p.choose(np.array([0.21, 0.0]), 0.0)    # half the search disc unknown
    assert xy[0] < 0.2 - 0.025 + 1e-9 and flat
    xy, z, flat = p.choose(np.array([0.5, 0.0]), 0.0)     # nothing known: no foothold
    assert np.isnan(z) and not flat


def test_foot_probe_fills_and_checks():
    m = TerrainMap(cell=0.01)
    assert m.insert_probe(0.5, 0.0, 0.02, sigma=0.003, t=0.0) >= 4      # cells within the foot radius
    assert abs(m(0.5, 0.0) - 0.02) < 1e-9 and np.isnan(m(0.53, 0.0))
    assert abs(m.sigma(0.5, 0.0) - 0.003) < 1e-6
    m.insert(patch(0.45, 0.55, -0.05, 0.05, 0.025), t=0.1, origin=np.array([0.2, 0.0, 0.15]))
    assert 0.02 < m(0.5, 0.0) < 0.025                                    # fused with the camera's look


def test_planner_prefers_well_seen_ground():
    """Two equally flat spots at the same distance: the planner takes the one the map is
    surer about; on an exact source (sigma 0) it would be a tie."""
    m = TerrainMap(cell=0.01)
    m.insert(patch(0.0, 0.2, -0.1, 0.1, 0.0), t=0.0, origin=np.array([0.1, 0.0, 0.1]))     # close look
    m.insert(patch(0.0, 0.2, 0.1, 0.3, 0.0), t=0.0, origin=np.array([0.1, 1.5, 0.1]))      # far look
    p = FootholdPlanner(m)
    assert m.sigma(0.1, 0.0) < 0.005 < m.sigma(0.1, 0.2)
    nominal = np.array([0.1, 0.105])                                      # just inside the far look
    xy, z, flat = p.choose(nominal, 0.0)
    assert flat and m.sigma(*xy) < 0.005                                  # stepped across to the close look
    p.cfg.sigma_cost = 0.0
    xy, z, flat = p.choose(nominal, 0.0)
    assert flat and np.allclose(xy, nominal)                              # without the cost: stays put


def test_depth_noise():
    n = DepthNoise(seed=0)
    depth = np.full((200, 320), 0.5)
    out = n(depth)
    ok = out > 0
    assert 0.005 < 1 - ok.mean() < 0.05                         # dropouts
    sigma = np.std(out[ok] - 0.5)
    assert 0.5 * n.k * 0.25 < sigma < 2 * n.k * 0.25             # sigma = k z^2
    near = n(np.full((50, 50), 0.05))
    assert np.all(near == 0)                                     # inside min range
    step = np.full((100, 100), 1.0)
    step[:, 50:] = 0.5
    s = n(step)
    mid = (s > 0.55) & (s < 0.95)
    assert mid[:, 48:52].any() and not mid[:, :45].any()          # flying pixels only at the edge
