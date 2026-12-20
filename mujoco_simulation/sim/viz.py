"""Scene overlays for the viewer and videos: the terrain map as a surface coloured by how
sure the robot is of each cell, and the support polygon with the centre of mass.

Both append geoms to an MjvScene (the passive viewer's user scene, or a Renderer's scene
after update_scene). Display only: the support polygon is the physics' (touch sensors and
the true centre of mass), so it works with any controller; the map is the robot's own, in
its planner frame (world with the true pose, its estimate frame otherwise, so pose drift
shows as the surface sliding against the real terrain).
"""
from __future__ import annotations

import mujoco
import numpy as np

from hexapod.stability import convex_hull, margin

SIGMA_GOOD = 0.001                 # m: at or below this a cell is drawn fully "well seen"
# confidence colours, from well seen to about to expire (log sigma between SIGMA_GOOD and the
# map's max_sigma); cells at a height step (more than max_edge to a neighbour) are grey
CONF_RGB = np.array([[0.10, 0.55, 0.95], [0.20, 0.80, 0.55], [0.95, 0.85, 0.15], [0.90, 0.20, 0.10]])
EDGE_RGB = np.array([0.30, 0.30, 0.32])
LOAD_N = 2.0                       # N on a foot's touch sensor for it to count as support


def confidence_rgb(sigma: np.ndarray, max_sigma: float) -> np.ndarray:
    """(N,) height sigmas -> (N, 3) colours along CONF_RGB (log scale)."""
    t = (np.log(np.maximum(sigma, SIGMA_GOOD)) - np.log(SIGMA_GOOD)) / (np.log(max_sigma) - np.log(SIGMA_GOOD))
    t = np.clip(t, 0.0, 1.0) * (len(CONF_RGB) - 1)
    k = np.minimum(t.astype(int), len(CONF_RGB) - 2)
    f = (t - k)[:, None]
    return CONF_RGB[k] * (1 - f) + CONF_RGB[k + 1] * f


def margin_rgba(m: float) -> np.ndarray:
    """Support margin -> colour: green with room, yellow tight, red outside."""
    if m >= 0.04:
        c = (0.15, 0.80, 0.30)
    elif m >= 0.015:
        c = (0.95, 0.80, 0.15)
    elif m >= 0.0:
        c = (0.95, 0.45, 0.10)
    else:
        c = (0.90, 0.10, 0.10)
    return np.array([*c, 0.95], np.float32)


class MapSurface:
    """The map near the robot as 2 cm tiles at the cell heights, coloured by confidence.
    Tiles are recomputed when the map changes (a camera frame, 5 Hz) or the robot has moved
    5 cm; drawing them is ~3 ms for the ~2800 tiles within `radius`."""

    def __init__(self, radius: float = 0.6, tile_cells: int = 2, alpha: float = 0.8):
        self.radius, self.k, self.alpha = radius, tile_cells, alpha
        self.key, self.pos, self.rgba, self.half = None, np.zeros((0, 3)), np.zeros((0, 4), np.float32), 0.0

    def update(self, M, centre, foot_margin: float, max_edge: float) -> None:
        key = (id(M), M.t, int(round(centre[0] / 0.05)), int(round(centre[1] / 0.05)))
        if key == self.key:
            return
        self.key = key
        k, n = self.k, M.h.shape[0]
        i0, j0 = M._index(centre[0] - self.radius, centre[1] - self.radius)
        span = int(np.ceil(2 * self.radius / M.cell / k)) * k
        i0, j0 = max(i0, 0), max(j0, 0)
        i1, j1 = min(i0 + span, n), min(j0 + span, n)
        # edges one cell wide: grey outlines the height steps themselves (with the planner's
        # foot margin everything near a stone turns grey; the camera inset shows that test)
        known, _, edge = M.flat_grid(i0, i1, j0, j1, M.cell, max_edge)
        sl = np.s_[i0:i1, j0:j1]
        h, sig = M.h[sl], np.sqrt(M._var_now(sl))
        # tiles: one per k x k block, from its first known cell; edge if any cell in it is
        ni, nj = (i1 - i0) // k, (j1 - j0) // k
        blk = lambda a: a[:ni * k, :nj * k].reshape(ni, k, nj, k)          # noqa: E731
        kb, eb = blk(known), blk(edge).any(axis=(1, 3))
        first = kb.reshape(ni, k, nj, k).transpose(0, 2, 1, 3).reshape(ni, nj, k * k).argmax(axis=2)
        anyk = kb.any(axis=(1, 3))
        di, dj = np.divmod(first, k)
        I = np.arange(ni)[:, None] * k + di
        J = np.arange(nj)[None, :] * k + dj
        hz, sg = h[I, J], sig[I, J]
        xs = (i0 + np.arange(ni) * k + k / 2) * M.cell - M.half
        ys = (j0 + np.arange(nj) * k + k / 2) * M.cell - M.half
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        keep = anyk & ((X - centre[0]) ** 2 + (Y - centre[1]) ** 2 <= self.radius ** 2)
        rgb = confidence_rgb(sg[keep], np.sqrt(M.max_var))
        rgb[eb[keep]] = EDGE_RGB
        self.pos = np.column_stack([X[keep], Y[keep], hz[keep]])
        self.rgba = np.column_stack([rgb, np.full(len(rgb), self.alpha)]).astype(np.float32)
        self.half = 0.46 * k * M.cell

    def draw(self, scn: mujoco.MjvScene, lift: float = 0.0015) -> int:
        size, eye = np.array([self.half, self.half, 0.0012]), np.eye(3).ravel()
        drawn = 0
        for p, c in zip(self.pos, self.rgba):
            if scn.ngeom >= scn.maxgeom:
                break
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_BOX, size, p + (0, 0, lift), eye, c)
            scn.ngeom += 1
            drawn += 1
        return drawn


class SupportView:
    """Support polygon of the loaded feet (touch sensors), centre of mass projected onto
    it, both coloured by the static stability margin (hexapod.stability.margin)."""

    def __init__(self, m: mujoco.MjModel):
        self.sites = [m.site(f"foot{i}").id for i in range(6)]
        self.adr = [int(m.sensor_adr[m.sensor(f"foot{i}_touch").id]) for i in range(6)]
        self.root = m.body("hub").id

    def state(self, d: mujoco.MjData) -> tuple[np.ndarray, np.ndarray, float]:
        """(loaded feet xyz (k, 3), centre of mass xyz, margin m; -inf below 3 feet)."""
        feet = np.array([d.site_xpos[s] for s, a in zip(self.sites, self.adr) if d.sensordata[a] > LOAD_N])
        com = d.subtree_com[self.root].copy()
        mg = margin(feet[:, :2], com[:2]) if len(feet) >= 3 else -np.inf
        return feet.reshape(-1, 3), com, mg

    def draw(self, scn: mujoco.MjvScene, d: mujoco.MjData) -> float:
        feet, com, mg = self.state(d)
        rgba = margin_rgba(mg)
        z0 = float(feet[:, 2].mean()) if len(feet) else float(com[2] - 0.13)
        if len(feet) >= 3:
            hull = convex_hull(feet[:, :2])
            zs = {tuple(np.round(f[:2], 9)): f[2] for f in feet}
            pts = [np.array([*p, zs.get(tuple(np.round(p, 9)), z0) + 0.003]) for p in hull]
            for a, b in zip(pts, pts[1:] + pts[:1]):
                if scn.ngeom >= scn.maxgeom:
                    break
                g = scn.geoms[scn.ngeom]
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), rgba)
                mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.003, a, b)
                scn.ngeom += 1
        if scn.ngeom < scn.maxgeom - 1:                       # centre of mass, dropped to the feet
            foot = np.array([com[0], com[1], z0 + 0.003])
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), rgba)
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.002, com, foot)
            scn.ngeom += 1
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_CYLINDER, np.array([0.014, 0.014, 0.002]),
                                foot, np.eye(3).ravel(), rgba)
            scn.ngeom += 1
        return mg


# Foot contact states as the robot's contact state machine reports them (hexapod.contact):
# AIR NEAR TOUCH LOADED RELEASE STALE FAULT
CONTACT_RGBA = np.array([[0.55, 0.55, 0.55, 0.60],     # AIR: grey
                         [0.35, 0.75, 1.00, 0.85],     # NEAR: light blue (proximity sees the ground)
                         [1.00, 0.85, 0.10, 0.95],     # TOUCH: yellow (pressure rising)
                         [0.10, 0.85, 0.25, 0.95],     # LOADED: green
                         [1.00, 0.50, 0.10, 0.95],     # RELEASE: orange (lifting)
                         [0.90, 0.10, 0.80, 0.95],     # STALE: magenta (no fresh reading)
                         [0.90, 0.05, 0.05, 0.95]],    # FAULT: red
                        np.float32)
CONTACT_NAMES = "ANTLRSF"
LATCH_RGBA = np.array([1.0, 1.0, 1.0, 0.9], np.float32)


class FeetView:
    """A disc at each foot tip coloured by its contact state, with a white rim on the feet
    the executor has latched (planted): the gap between a foot turning green and its rim
    appearing is the contact delay. Discs are wider than the foot so they show from above."""

    def __init__(self, m: mujoco.MjModel, radius: float = 0.02):
        self.sites = [m.site(f"foot{i}").id for i in range(6)]
        self.adr = [int(m.sensor_adr[m.sensor(f"foot{i}_touch").id]) for i in range(6)]
        self.r = radius                                     # the foot sites sit at the foot tips

    def physics_states(self, d: mujoco.MjData) -> np.ndarray:
        """No sensor model (blind controller): LOADED where the touch sensor carries load, else AIR."""
        return np.array([3 if d.sensordata[a] > LOAD_N else 0 for a in self.adr])

    def draw(self, scn: mujoco.MjvScene, d: mujoco.MjData, states=None, latched=()) -> np.ndarray:
        states = self.physics_states(d) if states is None else np.asarray(states, int)
        for i, s in enumerate(self.sites):
            if scn.ngeom >= scn.maxgeom - 1:
                break
            p = d.site_xpos[s] + (0, 0, 0.003)
            if i in latched:
                mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_CYLINDER,
                                    np.array([self.r + 0.006, self.r + 0.006, 0.0010]), p - (0, 0, 0.0008),
                                    np.eye(3).ravel(), LATCH_RGBA)
                scn.ngeom += 1
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_CYLINDER, np.array([self.r, self.r, 0.0012]),
                                p, np.eye(3).ravel(), CONTACT_RGBA[int(states[i])])
            scn.ngeom += 1
        return states


class Trail:
    """A path as a polyline of the last `maxlen` points at least `step` apart (drawn as thin
    capsules just above the ground under the hub)."""

    def __init__(self, rgba, step: float = 0.01, maxlen: int = 400, drop: float = 0.09, width: float = 0.005):
        self.rgba, self.step, self.maxlen, self.drop, self.width = np.asarray(rgba, np.float32), step, maxlen, drop, width
        self.pts: list[np.ndarray] = []

    def clear(self) -> None:
        self.pts = []

    def add(self, p) -> None:
        p = np.asarray(p, float) - (0, 0, self.drop)
        if not self.pts or np.linalg.norm(p[:2] - self.pts[-1][:2]) >= self.step:
            self.pts.append(p)
            if len(self.pts) > self.maxlen:
                self.pts.pop(0)

    def draw(self, scn: mujoco.MjvScene) -> None:
        for a, b in zip(self.pts, self.pts[1:]):
            if scn.ngeom >= scn.maxgeom:
                break
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), self.rgba)
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, self.width, a, b)
            scn.ngeom += 1


TRUE_RGBA = (0.15, 0.55, 0.95, 0.9)      # true path: blue (as the actual-motion arrow)
EST_RGBA = (0.90, 0.10, 0.80, 0.9)       # the robot's estimate: magenta (as the pose marker)
