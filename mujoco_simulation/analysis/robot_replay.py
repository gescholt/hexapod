"""Leg odometry replayed on a robot log, against the end pose measured on the floor.

    uv run python analysis/robot_replay.py SESSION_DIR --truth 2.0 0.05 -3   # dx dy (m), dyaw (deg)
    uv run python analysis/robot_replay.py runs/fake_session                  # truth.json (sim dry run)

Runs hexapod/pose.py LegOdometry on joint_state (measured angles). Which feet are planted
(--planted): "gait" (default) = the commanded foot height (servo_goals through leg_fk) is at
stance height, shifted by the goal -> joint lag measured from the log; "contact" = the
firmware's contact state is LOADED (--touch: TOUCH too); "both". Sim dry run
(Python tripod, 0.5 forward / 0.5 turn, 8 s, fitted lag 50 ms): gait 9 mm off over 0.79 m
(1.1%) and 1 deg over a 264 deg turn; contact 163 mm and 64 deg, because LOADED reads ~70 ms
after touchdown and lift-off ~100 ms late, so a lifting foot stays in the fit; both 105 mm
and 45 deg (too few feet). `hexapod-cli analyze odometry` is the companion's version of this
and also pins the tilt on a level floor; this one runs the sim's own LegOdometry, whose tilt
is free. No IMU is used, so this is the
odom controller's estimate: roll and pitch from the feet alone, no gyro, so PoseEKF does
not apply yet. Truth is the end pose in the start frame: dx forward, dy left (tape
measure and floor marks), dyaw CCW (deg). Prints the estimate, the error, and the
error as a share of the distance walked; --plot writes runs/robot_replay.png.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.contact import Contact  # noqa: E402
from hexapod.kinematics import Geometry  # noqa: E402
from hexapod.pose import LegOdometry  # noqa: E402
from tools import robot_log as rl  # noqa: E402


STANCE_TOL = 0.002      # m above the lowest commanded foot height that still counts as stance


def planted(sess: rl.Session, g: Geometry, t: np.ndarray, mode: str = "gait", touch: bool = False,
            lag: float | None = None) -> tuple[np.ndarray, float]:
    """(N, 6) bool planted feet at the joint_state times, and the lag used (s)."""
    if lag is None:
        lag = rl.tracking_lag(sess)[0]
    out = np.ones((len(t), 6), bool)
    if mode in ("gait", "both"):
        tl, L = rl.goal_feet(sess, g)
        if not len(tl):
            raise SystemExit("--planted gait needs servo_goals in the session")
        z = rl.hold(tl, L[:, :, 2], t - lag)
        z_st = np.nanpercentile(L[:, :, 2], 5, axis=0)
        out &= ~np.isnan(z) & (np.nan_to_num(z, nan=np.inf) < z_st + STANCE_TOL)
    if mode in ("contact", "both"):
        tc, S, _ = rl.contacts(sess)
        if not len(tc):
            raise SystemExit("--planted contact needs contact_state in the session")
        on = (Contact.TOUCH, Contact.LOADED) if touch else (Contact.LOADED,)
        st = rl.hold(tc, S.astype(float), t)
        out &= np.isin(st, on)
    return out, lag


def replay(sess: rl.Session, mode: str = "gait", touch: bool = False, lag: float | None = None,
           g: Geometry | None = None) -> dict:
    g = g or Geometry.load()
    t, q = rl.joints(sess)
    if not len(t):
        raise SystemExit("need joint_state in the session")
    down_all, lag = planted(sess, g, t, mode, touch, lag)
    odo = LegOdometry(g)
    body_z = None
    path = []
    for k in range(len(t)):
        if np.isnan(q[k]).any():
            continue
        Q = q[k].reshape(6, 3)
        down = list(np.flatnonzero(down_all[k]))
        if body_z is None:
            if len(down) < 3:
                continue
            body_z = -float(np.mean(odo.feet_body(Q)[down, 2]))
        pose = odo.update(Q, down, odom=np.zeros(3), body_z=body_z)
        path.append((t[k], *pose.t, *pose.rpy))
    p = np.array(path)
    yaw = np.unwrap(p[:, 6])
    dist = float(np.sum(np.linalg.norm(np.diff(p[:, 1:3], axis=0), axis=1)))
    return {"t": p[:, 0], "xyz": p[:, 1:4], "roll": p[:, 4], "pitch": p[:, 5], "yaw": yaw,
            "end": (float(p[-1, 1]), float(p[-1, 2]), float(np.rad2deg(yaw[-1] - yaw[0]))),
            "dist": dist, "fits": odo.fits, "holds": odo.holds, "lag": lag}


def main() -> None:
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("session", type=Path)
    ap.add_argument("--truth", type=float, nargs=3, metavar=("DX", "DY", "DYAW_DEG"),
                    help="measured end pose in the start frame (default: truth.json in the session)")
    ap.add_argument("--planted", choices=("gait", "contact", "both"), default="gait")
    ap.add_argument("--touch", action="store_true", help="contact: count TOUCH as planted too")
    ap.add_argument("--lag", type=float, help="s, goal -> joint lag for the gait phase (default: fitted)")
    ap.add_argument("--plot", action="store_true")
    a = ap.parse_args()
    sess = rl.load(a.session)
    r = replay(sess, a.planted, a.touch, a.lag)
    truth = a.truth
    if truth is None and (sess.path / "truth.json").exists():
        truth = json.loads((sess.path / "truth.json").read_text())["end_in_start_frame"]
    ex, ey, eyaw = r["end"]
    print(f"estimate: dx {ex:+.3f} m  dy {ey:+.3f} m  dyaw {eyaw:+.1f} deg  "
          f"(planted: {a.planted}, lag {1e3 * r['lag']:.0f} ms; path {r['dist']:.2f} m, {r['fits']} fits, {r['holds']} holds, "
          f"max |roll| {np.rad2deg(np.abs(r['roll']).max()):.1f} |pitch| {np.rad2deg(np.abs(r['pitch']).max()):.1f} deg)")
    if truth is not None:
        tx, ty, tyaw = truth
        e = np.hypot(ex - tx, ey - ty)
        d = max(np.hypot(tx, ty), 1e-6)
        dyaw = (eyaw - tyaw + 180) % 360 - 180          # the estimate counts full turns, a tape measure does not
        print(f"measured: dx {tx:+.3f} m  dy {ty:+.3f} m  dyaw {tyaw:+.1f} deg")
        share = f" = {100 * e / d:.1f}% of the distance" if d > 0.2 else ""
        print(f"error:    {1e3 * (ex - tx):+.0f} mm forward, {1e3 * (ey - ty):+.0f} mm left, "
              f"{dyaw:+.1f} deg yaw; {1e3 * e:.0f} mm{share}")
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(6, 5))
        ax.plot(r["xyz"][:, 0], r["xyz"][:, 1], lw=1.5, label="leg odometry")
        if truth is not None:
            ax.plot([0, truth[0]], [0, truth[1]], "o--", lw=1, label="measured start -> end")
        ax.set_aspect("equal")
        ax.set_xlabel("forward, m")
        ax.set_ylabel("left, m")
        ax.legend()
        out = ROOT / "runs" / "robot_replay.png"
        out.parent.mkdir(exist_ok=True)
        fig.savefig(out, dpi=120, bbox_inches="tight")
        print(f"wrote {out}")


if __name__ == "__main__":
    main()
