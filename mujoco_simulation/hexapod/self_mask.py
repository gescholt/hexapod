"""The robot's own legs in its depth camera image, from joint angles. No I/O, no MuJoCo.

Depth pixels on a leg must not reach the terrain map (a tibia in view reads as a 5 cm
post). The sim used to mask them with MuJoCo's segmentation render; the robot has only
its joint angles. Each link is a chain of capsules around its joint-axis segment
(`params.yaml` leg.hull: radii that enclose the CAD meshes, from tools/self_hull.py);
each capsule is drawn into the image as discs along its axis, grown by `margin` (joint
angles a read old, mount error, flying pixels at the leg's silhouette).

Camera convention as hexapod.terrain: looks along -z, +y image up, +x image right.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import yaml

from hexapod.kinematics import PARAMS, Geometry, leg_points, leg_to_body

LINKS = ("coxa", "femur", "tibia")


def link_frame(a: np.ndarray, b: np.ndarray, phi: float) -> np.ndarray:
    """(3, 3) rows x, y, z of a link's frame: x along a -> b, y horizontal across the leg
    (leg direction phi = mount yaw + coxa angle), z = x cross y."""
    x = (b - a) / max(float(np.linalg.norm(b - a)), 1e-12)
    side = np.array([-np.sin(phi), np.cos(phi), 0.0])
    y = side - (side @ x) * x
    y /= np.linalg.norm(y)
    return np.array([x, y, np.cross(x, y)])


def link_coords(p: np.ndarray, a: np.ndarray, b: np.ndarray, phi: float) -> np.ndarray:
    """Points (N, 3) -> (N, 3) link coordinates: (fraction along a -> b, y, z in m)."""
    F = link_frame(a, b, phi)
    c = (p - a) @ F.T
    c[:, 0] /= max(float(np.linalg.norm(b - a)), 1e-12)
    return c


def leg_chain(g: Geometry, i: int, q: np.ndarray) -> tuple[np.ndarray, float]:
    """Body-frame chain points (4, 3) of leg i (leg_points) and its leg direction."""
    P = np.array([leg_to_body(g, i, p) for p in leg_points(g, q)])
    return P, float(np.deg2rad(g.mount_deg[i]) + q[0])


@dataclass(frozen=True)
class Hull:
    """Per link: `span` (t0, t1) along the joint-axis segment as fractions (the servo
    housings stick out past the axes), cut into equal pieces; piece j is a capsule along
    the segment's direction, offset by `offset[j]` (y, z in the link frame), radius
    `radius[j]`. Fitted to the CAD meshes by tools/self_hull.py."""
    span: dict             # link -> (2,)
    offset: dict           # link -> (pieces, 2) m
    radius: dict           # link -> (pieces,) m

    @classmethod
    def load(cls, path=PARAMS) -> "Hull":
        h = yaml.safe_load(open(path))["leg"]["hull"]
        return cls({k: np.asarray(h[k]["span"], float) for k in LINKS},
                   {k: np.asarray(h[k]["offset"], float).reshape(-1, 2) for k in LINKS},
                   {k: np.asarray(h[k]["radius"], float) for k in LINKS})


class SelfMask:
    def __init__(self, g: Geometry | None = None, hull: Hull | None = None, margin: float = 0.01,
                 spacing: float = 0.5):
        """margin: m added to every radius. spacing: disc spacing along a capsule as a
        fraction of its radius (0.5: the union of discs is within ~3% of the capsule)."""
        self.g = g or Geometry.load()
        self.hull = hull or Hull.load()
        self.margin, self.spacing = margin, spacing

    def spheres(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Body-frame centres (N, 3) and radii (N,) of spheres covering every leg at joint
        angles q (18,), margin included."""
        q = np.reshape(q, (self.g.n_legs, 3))
        H = self.hull
        cs, rs = [], []
        for i in range(self.g.n_legs):
            P, phi = leg_chain(self.g, i, q[i])
            for k, link in enumerate(LINKS):
                a, b = P[k], P[k + 1]
                F = link_frame(a, b, phi)
                L = float(np.linalg.norm(b - a))
                t0, t1 = H.span[link]
                n = len(H.radius[link])
                for j in range(n):
                    ta, tb = t0 + (t1 - t0) * j / n, t0 + (t1 - t0) * (j + 1) / n
                    o = H.offset[link][j] @ F[1:]
                    r = H.radius[link][j] + self.margin
                    m = max(1, int(np.ceil((tb - ta) * L / (self.spacing * r))))
                    s = np.linspace(ta, tb, m + 1)[:, None]
                    cs.append(a + o + s * (b - a))
                    rs.append(np.full(m + 1, r))
        return np.concatenate(cs), np.concatenate(rs)

    def _rays(self, w: int, h: int, f: float) -> np.ndarray:
        """Unit ray per pixel (h * w, 3), camera frame; cached per image size."""
        key = (w, h, round(f, 6))
        if getattr(self, "_ray_key", None) != key:
            uu, vv = np.meshgrid((np.arange(w) + 0.5 - w / 2) / f, -(np.arange(h) + 0.5 - h / 2) / f)
            ray = np.stack([uu, vv, -np.ones_like(uu)], axis=-1).reshape(-1, 3)
            self._ray, self._ray_key = ray / np.linalg.norm(ray, axis=1, keepdims=True), key
        return self._ray

    def image(self, q: np.ndarray, cam_pos: np.ndarray, cam_mat: np.ndarray, fovy_deg: float,
              w: int, h: int) -> np.ndarray:
        """(h, w) bool, True on the robot's legs. cam_pos, cam_mat: the camera in the body
        frame (the mount the robot believes, calibration applied)."""
        import cv2
        c, r = self.spheres(q)
        pc = (c - cam_pos) @ np.asarray(cam_mat).reshape(3, 3)     # camera frame
        f = (h / 2) / np.tan(np.deg2rad(fovy_deg) / 2)
        tx, ty = (w / 2) / f, (h / 2) / f
        # keep spheres that reach into the view frustum (inward normals of its 4 side planes)
        n = np.array([[-1, 0, -tx], [1, 0, -tx], [0, -1, -ty], [0, 1, -ty]], float)
        n /= np.linalg.norm(n, axis=1, keepdims=True)
        seen = np.all(pc @ n.T >= -r[:, None], axis=1)
        pc, r = pc[seen], r[seen]
        z = -pc[:, 2]
        out = np.zeros((h, w), np.uint8)
        far = z > 2 * r
        # in front: a sphere of radius r at depth z subtends r / sqrt(z^2 - r^2) (tan of its
        # half angle); the disc is drawn round the projected centre
        u = w / 2 + f * pc[far, 0] / z[far]
        v = h / 2 - f * pc[far, 1] / z[far]
        rp = f * r[far] / np.sqrt(z[far] ** 2 - r[far] ** 2)
        for uu, vv, rr in zip(u, v, rp):
            cv2.circle(out, (int(round(uu - 0.5)), int(round(vv - 0.5))), int(np.ceil(rr)), 1, -1)
        # close to the camera the disc approximation fails: test each pixel's ray
        near = ~far
        if near.any():
            ray = self._rays(w, h, f)
            hit = np.zeros(h * w, bool)
            for cc, rr in zip(pc[near], r[near]):
                if cc @ cc <= rr * rr:
                    hit[:] = True               # the camera is inside a sphere
                    break
                s = ray @ cc                   # along-ray distance of the closest approach
                hit |= (s > 0) & (cc @ cc - s * s < rr * rr)
            out[hit.reshape(h, w)] = 1
        return out > 0
