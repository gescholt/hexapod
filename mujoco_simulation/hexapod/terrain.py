"""Terrain from a depth camera: depth image -> points -> heightmap. No I/O.

The stub of the S1 skill estimate_terrain(). Works the same on sim depth (MuJoCo) and on
a real depth camera, as long as the depth is metric distance along the optical axis.

Camera convention (MuJoCo's): the camera looks along its -z axis, +y is image up, +x is
image right. `cam_pos`, `cam_mat` give the camera frame in whatever frame the points
should come out in (world in sim; on the robot, a gravity-levelled frame from the IMU).

Heightmap frame ("level frame"): origin below the hub, x forward along the robot's
heading, z up. In sim the floor is z = 0; on the robot use the stance feet plane.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def depth_to_points(depth: np.ndarray, fovy_deg: float, cam_pos: np.ndarray, cam_mat: np.ndarray,
                    mask: np.ndarray | None = None, max_range: float = 4.0) -> np.ndarray:
    """(H, W) metric depth -> (N, 3) points. Pixels with depth beyond max_range (sky,
    far floor where depth noise grows) or masked out (mask False) are dropped."""
    h, w = depth.shape
    f = (h / 2) / np.tan(np.deg2rad(fovy_deg) / 2)
    u = np.arange(w) + 0.5 - w / 2
    v = np.arange(h) + 0.5 - h / 2
    uu, vv = np.meshgrid(u, v)
    keep = (depth > 0) & (depth < max_range)
    if mask is not None:
        keep &= mask
    d = depth[keep]
    pc = np.stack([uu[keep] / f * d, -vv[keep] / f * d, -d], axis=1)   # camera frame
    return cam_pos + pc @ np.asarray(cam_mat).reshape(3, 3).T


def to_level_frame(points: np.ndarray, hub_xy: np.ndarray, yaw: float) -> np.ndarray:
    """World points -> level frame: translate to the hub, rotate by -yaw. z is kept."""
    c, s = np.cos(yaw), np.sin(yaw)
    d = points[:, :2] - hub_xy
    return np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], points[:, 2]])


@dataclass
class Heightmap:
    z: np.ndarray          # (nx, ny) max height per cell, NaN where unobserved
    x0: float              # centre of cell [0, 0]
    y0: float
    cell: float

    @property
    def observed(self) -> np.ndarray:
        return ~np.isnan(self.z)

    def at(self, x: float, y: float) -> float:
        i = int(round((x - self.x0) / self.cell))
        j = int(round((y - self.y0) / self.cell))
        if 0 <= i < self.z.shape[0] and 0 <= j < self.z.shape[1]:
            return float(self.z[i, j])
        return float("nan")


def heightmap(points: np.ndarray, x_range: tuple[float, float], y_range: tuple[float, float],
              cell: float = 0.02) -> Heightmap:
    """Bin level-frame points into a grid, keeping the highest point per cell (a foot
    lands on the top of whatever is there)."""
    nx = int(np.ceil((x_range[1] - x_range[0]) / cell))
    ny = int(np.ceil((y_range[1] - y_range[0]) / cell))
    z = np.full((nx, ny), -np.inf)
    i = np.floor((points[:, 0] - x_range[0]) / cell).astype(int)
    j = np.floor((points[:, 1] - y_range[0]) / cell).astype(int)
    ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
    np.maximum.at(z, (i[ok], j[ok]), points[ok, 2])
    z[np.isinf(z)] = np.nan
    return Heightmap(z, x_range[0] + cell / 2, y_range[0] + cell / 2, cell)


class HeightQueries:
    """Queries a foothold planner needs from any ground-height source with
    `__call__(x, y) -> z` (NaN where unknown). Unknown counts as not flat."""

    def sigma(self, x: float, y: float) -> float:
        """Standard deviation of the height at (x, y): 0 for exact sources (sim truth)."""
        return 0.0

    def edge(self, x: float, y: float, r: float) -> float:
        """Largest height step between (x, y) and 8 points at radius r: 0 on a flat patch,
        inf if any of them is unknown."""
        h0 = self(x, y)
        hs = [self(x + r * np.cos(a), y + r * np.sin(a)) for a in np.arange(8) * np.pi / 4]
        if np.isnan(h0) or np.any(np.isnan(hs)):
            return np.inf
        return float(max(abs(h - h0) for h in hs))

    def path_max(self, p0, p1, half_width: float, step: float = 0.01) -> float:
        """Highest known ground in a corridor from p0 to p1 (xy), half_width either side
        (NaN if none of it is known)."""
        p0, p1 = np.asarray(p0[:2], float), np.asarray(p1[:2], float)
        v = p1 - p0
        n = max(2, int(np.linalg.norm(v) / step) + 1)
        side = np.array([-v[1], v[0]]) / (np.linalg.norm(v) + 1e-9)
        hs = [self(*(p0 + v * a + side * w)) for a in np.linspace(0, 1, n) for w in (-half_width, 0, half_width)]
        return float(np.nanmax(hs)) if not np.all(np.isnan(hs)) else float("nan")


class TerrainMap(HeightQueries):
    """Height map with memory, in a fixed (odom/world) frame, fused as in robot-centric
    elevation mapping (Fankhauser et al. 2014/2018): each cell keeps a height and a
    variance; each depth frame gives per cell a height (a quantile of its points) with a
    variance from the sensor and pose model, and the two are fused with a 1-D Kalman update.

    Measurement variance = (depth noise k r^2)^2 + (horizontal range * tilt sigma)^2 +
    pose height sigma^2: close looks count far more than far ones, so a far look no longer
    overwrites good close-up heights (the pose error grows with range: 0.5 deg is 13 mm at
    1.5 m). Variance grows with time (process noise: the pose estimate drifts), so old
    cells lose weight and eventually read unknown. A measurement far outside the cell's
    uncertainty (Mahalanobis gate) that is higher replaces it (something is there now);
    one that is lower only inflates the variance, so a single bad frame cannot dig a hole
    but a repeated one heals the cell.

    The camera sees the ground only from ~0.2 m ahead of the hub, so every foothold comes
    from memory of earlier frames. Cells with fewer than `min_points` points in a frame are
    not updated (glancing views, edges of the depth image)."""

    def __init__(self, cell: float = 0.01, half_size: float = 4.0, min_points: int = 3,
                 quantile: float | None = None, sigma_k: float = 0.004, sigma_tilt_deg: float = 0.5,
                 sigma_z: float = 0.003, process: float = 1e-6, gate: float = 4.0,
                 min_sigma: float = 0.001, max_sigma: float = 0.03):
        """quantile: per-cell height statistic within a frame; None = highest point (exact
        depth), 0.5 with noisy depth. sigma_k: depth noise sigma = k r^2 (params.yaml
        sensors.depth). sigma_tilt_deg, sigma_z: pose uncertainty per frame (0 with the
        true pose). process: variance growth, m^2/s. max_sigma: above this a cell reads
        unknown (NaN)."""
        self.cell, self.half, self.min_points, self.quantile = cell, half_size, min_points, quantile
        self.sigma_k, self.sigma_tilt, self.sigma_z = sigma_k, np.deg2rad(sigma_tilt_deg), sigma_z
        self.process, self.gate, self.min_var, self.max_var = process, gate, min_sigma ** 2, max_sigma ** 2
        n = int(round(2 * half_size / cell))
        self.h = np.full((n, n), np.nan)            # fused height
        self.var = np.full((n, n), np.inf)          # its variance at t_seen
        self.t_seen = np.full((n, n), -np.inf)
        self.t = 0.0                                # time of the latest frame

    def _index(self, x, y):
        return (np.floor((np.asarray(x) + self.half) / self.cell).astype(int),
                np.floor((np.asarray(y) + self.half) / self.cell).astype(int))

    def _var_now(self, sl=np.s_[:, :]) -> np.ndarray:
        return self.var[sl] + self.process * np.maximum(self.t - self.t_seen[sl], 0.0)

    @property
    def z(self) -> np.ndarray:
        """Heights the planner may use: NaN where never seen or no longer trusted."""
        return np.where(self._var_now() <= self.max_var, self.h, np.nan)

    def sigma(self, x: float, y: float) -> float:
        i, j = self._index(x, y)
        n = self.h.shape[0]
        return float(np.sqrt(self._var_now(np.s_[i, j]))) if 0 <= i < n and 0 <= j < n else float("inf")

    def insert(self, points: np.ndarray, t: float = 0.0, origin: np.ndarray | None = None) -> int:
        """Fuse one frame of points (N, 3) in the map frame, seen from `origin` (the camera;
        None = range-independent noise sigma_z). Returns cells updated."""
        self.t = max(self.t, t)
        n = self.h.shape[0]
        i, j = self._index(points[:, 0], points[:, 1])
        ok = (i >= 0) & (i < n) & (j >= 0) & (j < n)
        i, j, zp = i[ok], j[ok], points[ok, 2]
        cells, inv, count = np.unique(i * n + j, return_inverse=True, return_counts=True)
        if self.quantile is None:
            top = np.full(cells.size, -np.inf)
            np.maximum.at(top, inv, zp)
        else:                                   # sort by (cell, z), pick the quantile's rank
            order = np.lexsort((zp, inv))
            start = np.concatenate([[0], np.cumsum(count)[:-1]])
            top = zp[order][start + np.floor(self.quantile * (count - 1)).astype(int)]
        if origin is not None:
            d = points[ok] - origin
            r3 = np.full(cells.size, np.inf)
            rh = np.full(cells.size, np.inf)
            np.minimum.at(r3, inv, np.linalg.norm(d, axis=1))
            np.minimum.at(rh, inv, np.hypot(d[:, 0], d[:, 1]))
            var_m = (self.sigma_k * r3 ** 2) ** 2 + (rh * self.sigma_tilt) ** 2 + self.sigma_z ** 2
        else:
            var_m = np.full(cells.size, self.sigma_z ** 2)
        good = count >= self.min_points
        ci, cj = np.divmod(cells[good], n)
        return self._fuse(ci, cj, top[good], var_m[good], t)

    def insert_probe(self, x: float, y: float, z: float, sigma: float, t: float = 0.0,
                     radius: float = 0.01) -> int:
        """Fuse one direct ground-height reading (a landed foot: joint angles through the
        pose estimate) into the cells within `radius` of (x, y). Feet measure where the
        camera never looks (beside and behind the start pose, under the body)."""
        self.t = max(self.t, t)
        k = int(np.ceil(radius / self.cell))
        i0, j0 = self._index(x, y)
        di, dj = np.meshgrid(np.arange(-k, k + 1), np.arange(-k, k + 1), indexing="ij")
        ci, cj = (i0 + di).ravel(), (j0 + dj).ravel()
        cx = (ci + 0.5) * self.cell - self.half
        cy = (cj + 0.5) * self.cell - self.half
        n = self.h.shape[0]
        keep = (np.hypot(cx - x, cy - y) <= radius + self.cell / 2) & (ci >= 0) & (ci < n) & (cj >= 0) & (cj < n)
        ci, cj = ci[keep], cj[keep]
        return self._fuse(ci, cj, np.full(ci.size, float(z)), np.full(ci.size, sigma ** 2), t)

    def _fuse(self, ci, cj, zm, vm, t) -> int:
        """Kalman update of cells (ci, cj) with measurements zm, variances vm (see class)."""
        vm = np.maximum(vm, self.min_var)
        h, v = self.h[ci, cj], self._var_now((ci, cj))
        new = ~np.isfinite(h) | (v > self.max_var)          # nothing trusted there: take it
        dz = zm - h
        outside = ~new & (np.abs(dz) > self.gate * np.sqrt(v + vm))
        higher, lower = outside & (dz > 0), outside & (dz < 0)
        fuse = ~new & ~outside
        vf = np.where(fuse, v, 0.0)
        k = vf / (vf + vm)
        h_out = np.where(new | higher, zm, h + k * np.nan_to_num(dz))
        # lower outlier: keep the height but widen the variance so that the same reading
        # next frame falls inside the gate and mostly replaces it (heals in ~2 looks)
        v_out = np.where(new | higher, vm,
                         np.where(lower, np.maximum(v + vm, np.nan_to_num(dz) ** 2 / 4),
                                  np.maximum((1 - k) * v, self.min_var)))
        self.h[ci, cj], self.var[ci, cj], self.t_seen[ci, cj] = h_out, v_out, t
        return int(ci.size)

    def __call__(self, x: float, y: float) -> float:
        i, j = self._index(x, y)
        n = self.h.shape[0]
        if 0 <= i < n and 0 <= j < n and self._var_now(np.s_[i, j]) <= self.max_var:
            return float(self.h[i, j])
        return float("nan")

    def flat_grid(self, i0: int, i1: int, j0: int, j1: int, r: float, max_edge: float
                  ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """For cells [i0:i1, j0:j1]: (known, flat, edge). flat = known and no height step above
        max_edge to the 8 cells at radius r (rounded to cells): the planner's edge test
        (HeightQueries.edge) on the grid, vectorised; agrees with it on ~95% of cells (cell
        rounding). Unknown neighbours make a cell not flat (as for the planner); edge = a
        measured step above max_edge to a known neighbour."""
        n = self.h.shape[0]
        k = max(1, int(round(r / self.cell)))
        pad = np.full((i1 - i0 + 2 * k, j1 - j0 + 2 * k), np.nan)
        a0, a1, b0, b1 = max(i0 - k, 0), min(i1 + k, n), max(j0 - k, 0), min(j1 + k, n)
        if a0 < a1 and b0 < b1:
            sl = np.s_[a0:a1, b0:b1]
            pad[a0 - (i0 - k):a1 - (i0 - k), b0 - (j0 - k):b1 - (j0 - k)] = np.where(
                self._var_now(sl) <= self.max_var, self.h[sl], np.nan)
        c = pad[k:-k, k:-k]
        known = np.isfinite(c)
        worst = np.zeros_like(c)
        step_known = np.zeros_like(c)
        for di, dj in ((k, 0), (-k, 0), (0, k), (0, -k), (k, k), (k, -k), (-k, k), (-k, -k)):
            nb = pad[k + di:pad.shape[0] - k + di, k + dj:pad.shape[1] - k + dj]
            step = np.abs(nb - c)
            worst = np.maximum(worst, np.where(np.isfinite(step), step, np.inf))
            step_known = np.maximum(step_known, np.where(np.isfinite(step), step, 0.0))
        return known, known & (worst <= max_edge), known & (step_known > max_edge)
