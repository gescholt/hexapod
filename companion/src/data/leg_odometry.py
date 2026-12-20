"""Leg odometry replayed on a recorded walk, against the end pose measured on the floor.

The body pose is fitted (Kabsch) to the feet that are planted, each recorded in a
fixed frame when it lands; feet come from measured ``joint_state`` angles through
:class:`data.leg_kinematics.LegKinematics`. There is no IMU stream, so roll and
pitch come from the feet alone and heading has no gyro.

Which feet are planted:

- ``"gait"`` (default): the commanded foot height (``servo_goals`` through the
  same kinematics) is at stance height, shifted by the fitted goal -> joint lag.
  This is the firmware's own swing phase, as the servos follow it.
- ``"contact"``: the firmware contact state is LOADED (``touch=True``: TOUCH too).

In a MuJoCo simulation of the firmware tripod (0.5 forward / 0.5 yaw for 8 s),
``gait`` came out 3.5 % short over 0.79 m and 5 deg short over a 175 deg turn;
``contact`` was 20 % and 43 deg off, because LOADED reads ~70 ms after touchdown
and lift-off ~100 ms late, so a lifting foot stays in the fit. The robot will
say which holds.

Without an IMU nothing holds roll and pitch, so a small tilt error carries into
every newly recorded foot and can run away (in a simulated forward-and-turn
session the fit drifted to 40 deg of tilt and 20 % distance error). On a level
floor (``level=True``, the default) each foot that lands is recorded at the floor
height of the first stance, which pins the tilt; pass ``level=False`` on uneven
ground.

Frames: positions in mm in the start body frame (x right, y forward, z up, frame
B at the first fit); yaw counter-clockwise. numpy only, Qt-free.
"""

from __future__ import annotations

import numpy as np

from .leg_kinematics import LegKinematics
from .walk_analysis import NUM_LEGS, WalkSeries, hold, tracking_lag

STANCE_TOL_MM = (
    2.0  # above the lowest commanded foot height that still counts as stance
)
MIN_AREA_MM2 = 4000.0  # smallest support triangle trusted for a fit


def rigid_fit(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Rotation R and translation t minimising |R a + t - b| (rows are points)."""
    ca, cb = a.mean(0), b.mean(0)
    h = (a - ca).T @ (b - cb)
    u, _, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    return r, cb - r @ ca


def _area(xy: np.ndarray) -> float:
    """Area of the convex hull of a few 2-D points (mm^2)."""
    if len(xy) < 3:
        return 0.0
    c = xy.mean(0)
    order = np.argsort(np.arctan2(xy[:, 1] - c[1], xy[:, 0] - c[0]))
    p = xy[order]
    x, y = p[:, 0], p[:, 1]
    return 0.5 * abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def planted(
    series: WalkSeries,
    kin: LegKinematics,
    mode: str = "gait",
    touch: bool = False,
    lag_s: float | None = None,
) -> tuple[np.ndarray, float]:
    """(N, 6) planted feet at the joint_state times, and the lag used (s)."""
    t = series.t_joint
    if lag_s is None:
        fit = tracking_lag(series)
        lag_s = fit["lag_s"] if fit else 0.0
    out = np.ones((len(t), NUM_LEGS), bool)
    if mode in ("gait", "both"):
        if not len(series.t_goal):
            raise ValueError("planted='gait' needs servo_goals in the session")
        z = np.full((len(series.t_goal), NUM_LEGS), np.nan)
        for k, q in enumerate(series.goals):
            if np.isfinite(q).all():
                z[k] = kin.feet(q)[:, 2]
        stance = np.nanpercentile(z, 5, axis=0)
        # The firmware sends an empty servo_goals frame when its goal lock is busy
        # (app/tasks.cpp falls back to the, empty, maintenance targets): skip those.
        full = np.isfinite(z).all(axis=1)
        zt = hold(series.t_goal[full], z[full], t - lag_s)
        out &= np.nan_to_num(zt, nan=np.inf) < stance + STANCE_TOL_MM
    if mode in ("contact", "both"):
        if not len(series.t_contact):
            raise ValueError("planted='contact' needs contact_state in the session")
        on = (2, 3) if touch else (3,)
        st = hold(series.t_contact, series.contact.astype(float), t)
        out &= np.isin(st, on)
    if mode not in ("gait", "contact", "both"):
        raise ValueError(f"unknown planted mode: {mode}")
    return out, float(lag_s)


def replay_odometry(
    series: WalkSeries,
    kin: LegKinematics | None = None,
    mode: str = "gait",
    touch: bool = False,
    lag_s: float | None = None,
    level: bool = True,
) -> dict:
    """Run leg odometry over the walk (``level``: feet land on one flat floor).

    Returns ``t`` (s), ``xyz`` (mm, start frame), ``yaw_deg`` (unwrapped),
    ``roll_deg``/``pitch_deg``, ``end`` = (dx forward mm, dy left mm, dyaw deg) in
    the start frame, ``path_mm``, ``fits``/``holds`` and the ``lag_s`` used.
    """
    kin = kin or LegKinematics()
    if not len(series.t_joint):
        raise ValueError("odometry needs joint_state in the session")
    down_all, lag_s = planted(series, kin, mode, touch, lag_s)
    feet_world: dict = {}
    rot, trans = None, None
    floor_z = 0.0
    fits = holds = 0
    path = []
    for k, t in enumerate(series.t_joint):
        q = series.joints[k]
        if not np.isfinite(q).all():
            continue
        body = kin.feet(q)
        down = set(np.flatnonzero(down_all[k]).tolist())
        if rot is None:
            if len(down) < 3:
                continue
            rot, trans = np.eye(3), np.zeros(3)  # start frame = first body frame
            feet_world = {i: body[i].copy() for i in down}
            floor_z = float(np.mean([p[2] for p in feet_world.values()]))
        else:
            feet_world = {i: p for i, p in feet_world.items() if i in down}
            legs = sorted(feet_world)
            world = (
                np.array([feet_world[i] for i in legs]) if legs else np.zeros((0, 3))
            )
            if len(legs) >= 3 and _area(world[:, :2]) >= MIN_AREA_MM2:
                rot, trans = rigid_fit(body[legs], world)
                fits += 1
            else:
                holds += 1
            for i in down - set(feet_world):
                feet_world[i] = rot @ body[i] + trans  # newly landed
                if level:
                    feet_world[i][2] = floor_z
        yaw = np.arctan2(rot[1, 0], rot[0, 0])
        pitch = np.arcsin(-np.clip(rot[2, 0], -1.0, 1.0))
        roll = np.arctan2(rot[2, 1], rot[2, 2])
        path.append((t, *trans, roll, pitch, yaw))
    if not path:
        raise ValueError("never three planted feet: no pose to fit")
    p = np.array(path)
    yaw = np.unwrap(p[:, 6])
    # Body frame B: x right, y forward. Report forward / left like a floor measurement.
    forward, left = p[-1, 2] - p[0, 2], -(p[-1, 1] - p[0, 1])
    return {
        "t": p[:, 0],
        "xyz": p[:, 1:4],
        "roll_deg": np.degrees(p[:, 4]),
        "pitch_deg": np.degrees(p[:, 5]),
        "yaw_deg": np.degrees(yaw),
        "end": (float(forward), float(left), float(np.degrees(yaw[-1] - yaw[0]))),
        "path_mm": float(np.sum(np.linalg.norm(np.diff(p[:, 1:3], axis=0), axis=1))),
        "fits": fits,
        "holds": holds,
        "lag_s": lag_s,
    }


def compare_to_truth(end: tuple, truth: tuple) -> dict:
    """Odometry end pose vs the measured one, both (forward mm, left mm, dyaw deg)."""
    ex, ey, eyaw = end
    tx, ty, tyaw = truth
    err = float(np.hypot(ex - tx, ey - ty))
    dist = float(np.hypot(tx, ty))
    return {
        "forward_err_mm": ex - tx,
        "left_err_mm": ey - ty,
        # a 360 deg turn measured as 0 (or -150 as +210) is the same heading
        "yaw_err_deg": (eyaw - tyaw + 180.0) % 360.0 - 180.0,
        "err_mm": err,
        "err_share": err / dist if dist > 200.0 else None,
    }
