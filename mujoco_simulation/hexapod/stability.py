"""Static stability margin: signed distance from the centre-of-mass ground projection to
the nearest edge of the support polygon (convex hull of planted feet). Positive = inside.
Fewer than three planted feet gives -inf (no support polygon)."""
from __future__ import annotations

import numpy as np


def _cross(a: np.ndarray, b: np.ndarray) -> float:
    return float(a[0] * b[1] - a[1] * b[0])


def convex_hull(pts: np.ndarray) -> np.ndarray:
    """Counter-clockwise hull of 2-D points (monotone chain)."""
    pts = np.unique(np.asarray(pts, dtype=float), axis=0)
    if len(pts) < 3:
        return pts
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def half(seq):
        h: list[np.ndarray] = []
        for p in seq:
            while len(h) >= 2 and _cross(h[-1] - h[-2], p - h[-2]) <= 0:
                h.pop()
            h.append(p)
        return h

    lower, upper = half(pts), half(pts[::-1])
    return np.array(lower[:-1] + upper[:-1])


def margin(feet_xy: np.ndarray, com_xy: np.ndarray) -> float:
    """Signed distance (m) from com_xy to the support polygon boundary of feet_xy."""
    if len(feet_xy) < 3:
        return -np.inf
    hull = convex_hull(feet_xy)
    if len(hull) < 3:
        return -np.inf
    d = np.inf
    for a, b in zip(hull, np.roll(hull, -1, axis=0)):
        e = b - a
        # CCW hull: interior is to the left; signed distance = cross(e, p - a) / |e|
        d = min(d, _cross(e, com_xy - a) / np.linalg.norm(e))
    return float(d)
