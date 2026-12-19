"""Leg hull for the camera's self mask: capsules around each link's joint-axis segment
that enclose the link's CAD meshes (and the foot sensor sphere).

    uv run python tools/self_hull.py          # print the hull for params.yaml leg.hull
    uv run python tools/self_hull.py --check  # params.yaml hull still encloses the meshes

Each link (coxa: coxa axis -> femur axis, femur: femur axis -> knee, tibia: knee -> foot
tip; points from hexapod.kinematics.leg_points) is described in its own frame (fraction
along the segment, y across the leg, z = x cross y; hexapod.self_mask.link_frame). The mesh
vertices are the same in that frame on every leg and pose. The span covers them along the
segment (servo housings stick out past the axes); it is cut into PIECES pieces; per piece
the offset is the midrange of the vertices' (y, z) and the radius the largest distance
from it. Rerun after a new URDF.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

from hexapod.kinematics import PARAMS, Geometry  # noqa: E402
from hexapod.self_mask import LINKS, Hull, leg_chain, link_coords  # noqa: E402

MODEL = ROOT / "model" / "hexapod.xml"
PIECES = 4
BODY = {"coxa": "coxa", "femur": "mx28_femur", "tibia": "mx28_tibia"}


def link_vertices(m: mujoco.MjModel, d: mujoco.MjData, i: int) -> dict[str, np.ndarray]:
    """Hub-frame vertices of leg i's link meshes (and its foot sphere, sampled), per link."""
    hub = m.body("hub").id
    R0, p0 = d.xmat[hub].reshape(3, 3), d.xpos[hub]
    out = {}
    for link, name in BODY.items():
        b = m.body(f"leg_{i + 1}_{name}").id
        pts = []
        for gid in np.flatnonzero(m.geom_bodyid == b):
            if m.geom_type[gid] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            mid = m.geom_dataid[gid]
            v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            pts.append(d.geom_xpos[gid] + v @ d.geom_xmat[gid].reshape(3, 3).T)
        if link == "tibia":
            s = m.site(f"foot{i}").id
            u = np.random.default_rng(0).standard_normal((200, 3))
            u /= np.linalg.norm(u, axis=1, keepdims=True)
            pts.append(d.site_xpos[s] + m.site_size[s][0] * u)
        out[link] = (np.concatenate(pts) - p0) @ R0
    return out


def samples(poses: int = 20, seed: int = 0) -> dict[str, np.ndarray]:
    """Link coordinates (hexapod.self_mask.link_coords) of every mesh vertex, per link, over
    random joint angles and all six legs (the meshes ride rigidly on the links, so this
    checks that as well as giving the fit its points)."""
    g = Geometry.load()
    m = mujoco.MjModel.from_xml_path(str(MODEL))
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    out = {k: [] for k in LINKS}
    for _ in range(poses):
        d.qpos[:] = 0
        d.qpos[3] = 1
        d.qpos[7:] = rng.uniform(np.tile(g.limits[:, 0], 6), np.tile(g.limits[:, 1], 6))
        mujoco.mj_forward(m, d)
        q = d.qpos[7:].reshape(6, 3)
        for i in range(6):
            P, phi = leg_chain(g, i, q[i])
            V = link_vertices(m, d, i)
            for k, link in enumerate(LINKS):
                out[link].append(link_coords(V[link], P[k], P[k + 1], phi))
    return {k: np.concatenate(v) for k, v in out.items()}


def fit(pieces: int = PIECES) -> dict:
    """span, per-piece offset (midrange of y, z) and enclosing radius per link."""
    out = {}
    for link, c in samples().items():
        t0, t1 = np.floor(c[:, 0].min() * 1000) / 1000, np.ceil(c[:, 0].max() * 1000) / 1000
        j = np.clip(((c[:, 0] - t0) / (t1 - t0) * pieces).astype(int), 0, pieces - 1)
        off, rad = np.zeros((pieces, 2)), np.zeros(pieces)
        for p in range(pieces):
            yz = c[j == p, 1:]
            off[p] = (yz.min(0) + yz.max(0)) / 2
            rad[p] = np.linalg.norm(yz - off[p], axis=1).max()
        # a capsule's round ends reach past its piece; the pieces abut, so only the outer
        # ends overshoot, by one radius: fine for a mask
        out[link] = {"span": [round(float(t0), 3), round(float(t1), 3)],
                     "offset": np.round(off, 4).tolist(), "radius": np.round(rad + 0.0005, 4).tolist()}
    return out


def enclosed(hull: Hull) -> dict[str, float]:
    """Worst excess (m) of any mesh vertex outside the hull, per link (<= 0: enclosed)."""
    worst = {}
    for link, c in samples(poses=5, seed=1).items():
        t0, t1 = hull.span[link]
        n = len(hull.radius[link])
        j = np.clip(((c[:, 0] - t0) / (t1 - t0) * n).astype(int), 0, n - 1)
        inside_span = (c[:, 0] >= t0 - 1e-6) & (c[:, 0] <= t1 + 1e-6)
        d = np.linalg.norm(c[:, 1:] - hull.offset[link][j], axis=1) - hull.radius[link][j]
        worst[link] = float(max(d.max(), 0.0 if inside_span.all() else 1.0))
    return worst


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    if a.check:
        worst = enclosed(Hull.load())
        print({k: round(v * 1000, 2) for k, v in worst.items()}, "mm outside")
        if any(v > 1e-4 for v in worst.values()):
            sys.exit("params.yaml leg.hull no longer encloses the meshes: rerun tools/self_hull.py")
        print("ok")
        return
    for link, h in fit().items():
        print(f"    {link}:")
        print(f"      span: {h['span']}")
        print(f"      offset: {h['offset']}")
        print(f"      radius: {h['radius']}")


if __name__ == "__main__":
    main()
