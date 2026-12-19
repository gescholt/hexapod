"""Camera mount calibration from the floor and the feet. No I/O.

Standing on flat floor, the depth camera sees the floor as a plane and the feet (joint
angles + forward kinematics) lie on the same plane. With the mount pose the robot
believes (CAD), the camera's floor plane, mapped into the body frame, should coincide with
the plane through the feet; any difference is mount error. A plane fixes two rotations
(the camera's pitch and roll relative to the floor) and one offset (mount height); yaw
about the floor normal and the mount's horizontal position are not observable from it.

The correction is the smallest rotation C (in the camera frame) and the shift along the
floor normal that make them agree: mount_mat -> mount_mat @ C, mount_pos -> mount_pos +
dpos. No IMU, no fixture: a flat patch of floor in view and all feet down.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def fit_plane(points: np.ndarray, tol: float = 0.004, iters: int = 200, seed: int = 0
              ) -> tuple[np.ndarray, float, np.ndarray]:
    """RANSAC for the plane with most points within `tol`, then least squares on those.
    Returns (unit normal n, offset d, inlier mask) with n . p = d, oriented so the origin
    lies on the positive side (n . 0 > d): for points in the camera or body frame, n points
    from the floor towards the robot."""
    pts = np.asarray(points, float)
    if len(pts) < 3:
        raise ValueError("need at least 3 points")
    rng = np.random.default_rng(seed)
    best = None
    if len(pts) > 3:
        for _ in range(iters):
            a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
            n = np.cross(b - a, c - a)
            if np.linalg.norm(n) < 1e-9:
                continue
            n /= np.linalg.norm(n)
            inl = np.abs(pts @ n - n @ a) < tol
            if best is None or inl.sum() > best.sum():
                best = inl
    inl = best if best is not None and best.sum() >= 3 else np.ones(len(pts), bool)
    for _ in range(2):                     # least squares, then re-select inliers once
        c = pts[inl].mean(axis=0)
        x = pts[inl] - c
        n = np.linalg.eigh(x.T @ x)[1][:, 0]     # smallest-variance direction
        if n @ c > 0:                      # origin on the positive side: d = n.c < 0
            n = -n
        new = np.abs(pts @ n - n @ c) < tol
        if new.sum() < 3:
            break
        inl = new
    return n, float(n @ c), inl


def min_rotation(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Smallest rotation R with R a = b (unit vectors)."""
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v, c = np.cross(a, b), float(a @ b)
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3) if c > 0 else -np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


@dataclass
class MountFix:
    C: np.ndarray          # rotation, camera frame: corrected mount_mat = mount_mat @ C
    dpos: np.ndarray       # body frame: corrected mount_pos = mount_pos + dpos
    angle_deg: float       # size of the rotation correction
    floor_rms: float       # m, plane fit residual of the floor inliers
    feet_rms: float        # m, plane fit residual of the feet
    inliers: int


def calibrate_mount(points_cam: np.ndarray, feet_body: np.ndarray, mount_pos: np.ndarray,
                    mount_mat: np.ndarray, tol: float = 0.004, min_inliers: int = 500) -> MountFix:
    """points_cam: depth points in the camera frame (floor in view, robot masked out; keep
    to close range, where depth is good). feet_body: (n >= 3, 3) foot contact points in the
    body frame from joint angles, all on the floor. mount_pos, mount_mat: the believed
    camera pose in the body frame."""
    n_c, d_c, inl = fit_plane(points_cam, tol)
    if inl.sum() < min_inliers:
        raise ValueError(f"floor not found: {inl.sum()} inlier points")
    feet = np.asarray(feet_body, float)
    n_b, d_b, _ = fit_plane(feet, tol=np.inf)
    M = np.asarray(mount_mat, float).reshape(3, 3)
    C = min_rotation(n_c, M.T @ n_b)
    # with the rotation fixed, body-frame floor offset = n_b . mount_pos + d_c; match d_b
    dpos = (d_b - d_c - n_b @ np.asarray(mount_pos, float)) * n_b
    floor_rms = float(np.sqrt(np.mean((points_cam[inl] @ n_c - d_c) ** 2)))
    feet_rms = float(np.sqrt(np.mean((feet @ n_b - d_b) ** 2)))
    ang = float(np.rad2deg(np.arccos(np.clip((np.trace(C) - 1) / 2, -1, 1))))
    return MountFix(C, dpos, ang, floor_rms, feet_rms, int(inl.sum()))
