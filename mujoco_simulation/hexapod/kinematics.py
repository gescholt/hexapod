"""Leg kinematics for the HexNav hexapod (geometry from model/params.yaml, CAD values).

Conventions (match model/build_mjcf.py):
  body frame: x forward, y left, z up, origin at the body centre on the femur-axis plane.
  leg i: coxa (hip yaw) axis at mount_xy[i], pointing along mount_deg[i] at servo centre.
  leg frame: x radially outward along mount_deg, z up, origin on the coxa axis at body z = 0.
  q = (coxa, femur, knee), all zero with the servos centred (the firmware home pose):
    coxa  yaw about +z,
    femur pitch, positive lifts the femur,
    knee  pitch, positive folds the tibia up relative to the femur.
  The femur and tibia vectors at q = 0 are not horizontal (the knee axis sits 15 mm below
  the femur axis and the tibia hangs nearly straight down); their angles at q = 0 are the
  offsets femur_off and tibia_off, so the planar angles are q2 + femur_off and q3 + tibia_off.

Body pose: foot targets can be given in the "neutral frame" (the body frame of a level,
unshifted body) together with a BodyPose, the body's offset and tilt in that frame. The
feet stay put and only the hub moves. Rotation order is yaw, then pitch, then roll (ZYX).

Joint limits come from params.yaml (joint_limits_deg). solve_ik checks or clamps them;
leg_ik and body_ik do not, so the gait table can see the raw angles.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

PARAMS = Path(__file__).resolve().parent.parent / "model" / "params.yaml"


@dataclass(frozen=True)
class Geometry:
    n_legs: int
    mount_xy: np.ndarray            # (n_legs, 2) coxa axes in the body frame, m
    mount_deg: tuple[float, ...]    # leg direction at servo centre
    coxa: float                     # coxa axis -> femur axis, radial
    femur: float                    # femur axis -> knee axis, length
    tibia: float                    # knee axis -> foot tip, length
    femur_off: float = 0.0          # planar femur angle at q2 = 0, rad
    tibia_off: float = 0.0          # planar knee angle (tibia rel. femur) at q3 = 0, rad
    limits: np.ndarray | None = None   # (3, 2) rad, rows coxa/femur/knee, [lo, hi]
    names: tuple[str, ...] = ()

    @classmethod
    def load(cls, path: Path = PARAMS) -> "Geometry":
        p = yaml.safe_load(Path(path).read_text())
        legs = p["layout"]["legs"]
        assert len(legs) == p["layout"]["n_legs"]
        leg = p["leg"]
        fr, fz = leg["femur"]
        tr, tz = leg["tibia"]
        a_f = np.arctan2(fz, fr)
        return cls(
            n_legs=len(legs),
            mount_xy=np.array([l["mount"] for l in legs], float),
            mount_deg=tuple(float(l["yaw_deg"]) for l in legs),
            coxa=leg["coxa"],
            femur=float(np.hypot(fr, fz)),
            tibia=float(np.hypot(tr, tz)),
            femur_off=float(a_f),
            tibia_off=float(np.arctan2(tz, tr) - a_f),
            limits=np.deg2rad(np.array([p["joint_limits_deg"][j] for j in ("coxa", "femur", "knee")], float)),
            names=tuple(l["name"] for l in legs),
        )


def leg_fk(g: Geometry, q: np.ndarray) -> np.ndarray:
    """Foot position in the leg frame for joint angles q = (coxa, femur, knee)."""
    q1, q2, q3 = q
    t2, t23 = q2 + g.femur_off, q2 + g.femur_off + q3 + g.tibia_off
    r = g.coxa + g.femur * np.cos(t2) + g.tibia * np.cos(t23)
    z = g.femur * np.sin(t2) + g.tibia * np.sin(t23)
    return np.array([r * np.cos(q1), r * np.sin(q1), z])


def leg_points(g: Geometry, q: np.ndarray) -> np.ndarray:
    """(4, 3) leg-frame points of the chain for joint angles q: coxa axis (at the femur-axis
    height), femur axis, knee axis, foot tip. The last one is leg_fk."""
    q1, q2, q3 = q
    t2, t23 = q2 + g.femur_off, q2 + g.femur_off + q3 + g.tibia_off
    r = np.array([0.0, g.coxa, g.coxa + g.femur * np.cos(t2), 0.0])
    z = np.array([0.0, 0.0, g.femur * np.sin(t2), 0.0])
    r[3], z[3] = r[2] + g.tibia * np.cos(t23), z[2] + g.tibia * np.sin(t23)
    return np.stack([r * np.cos(q1), r * np.sin(q1), z], axis=1)


def leg_ik(g: Geometry, p: np.ndarray) -> np.ndarray:
    """Joint angles reaching foot position p (leg frame), knee-up branch.

    Raises ValueError when p is out of reach.
    """
    x, y, z = p
    q1 = np.arctan2(y, x)
    r = np.hypot(x, y) - g.coxa
    d2 = r * r + z * z
    c3 = (d2 - g.femur**2 - g.tibia**2) / (2 * g.femur * g.tibia)
    if not -1.0 <= c3 <= 1.0:
        raise ValueError(f"foot target {p} out of reach (cos knee = {c3:.3f})")
    t3 = -np.arccos(c3)  # knee-up ("arched") branch: tibia bends down from the femur line
    t2 = np.arctan2(z, r) - np.arctan2(g.tibia * np.sin(t3), g.femur + g.tibia * np.cos(t3))
    return np.array([q1, t2 - g.femur_off, t3 - g.tibia_off])


def body_to_leg(g: Geometry, i: int, p_body: np.ndarray) -> np.ndarray:
    """Express a body-frame point in leg i's frame."""
    phi = np.deg2rad(g.mount_deg[i])
    c, s = np.cos(phi), np.sin(phi)
    v = p_body - np.array([*g.mount_xy[i], 0.0])
    return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2]])


def leg_to_body(g: Geometry, i: int, p_leg: np.ndarray) -> np.ndarray:
    phi = np.deg2rad(g.mount_deg[i])
    c, s = np.cos(phi), np.sin(phi)
    x, y, z = p_leg
    mx, my = g.mount_xy[i]
    return np.array([mx + c * x - s * y, my + s * x + c * y, z])


def stance_feet(g: Geometry, reach: float, body_height: float) -> np.ndarray:
    """Neutral foot positions (n_legs x 3) in the body frame: each foot `reach` out from its
    coxa axis along the leg direction, `body_height` below the femur-axis plane."""
    return np.array([leg_to_body(g, i, np.array([reach, 0.0, -body_height])) for i in range(g.n_legs)])


def stance_radius(g: Geometry, reach: float) -> float:
    """Mean horizontal distance of the neutral feet from the body centre: the length that
    size-dependent settings (camera distance, arrows, yaw-to-foot-speed) scale with."""
    return float(np.mean(np.linalg.norm(stance_feet(g, reach, 0.0)[:, :2], axis=1)))


def body_ik(g: Geometry, feet_body: np.ndarray) -> np.ndarray:
    """Joint angles (n_legs x 3) for body-frame foot targets."""
    return np.array([leg_ik(g, body_to_leg(g, i, f)) for i, f in enumerate(feet_body)])


# --- body pose -------------------------------------------------------------------------

@dataclass(frozen=True)
class BodyPose:
    """Body offset from the neutral stance: shift (m) and roll/pitch/yaw (rad)."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0

    def rotation(self) -> np.ndarray:
        cr, sr = np.cos(self.roll), np.sin(self.roll)
        cp, sp = np.cos(self.pitch), np.sin(self.pitch)
        cy, sy = np.cos(self.yaw), np.sin(self.yaw)
        rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        return rz @ ry @ rx

    def quat(self) -> np.ndarray:
        """(w, x, y, z), same rotation, for MuJoCo."""
        cr, sr = np.cos(self.roll / 2), np.sin(self.roll / 2)
        cp, sp = np.cos(self.pitch / 2), np.sin(self.pitch / 2)
        cy, sy = np.cos(self.yaw / 2), np.sin(self.yaw / 2)
        return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                         cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def neutral_to_body(pose: BodyPose, points: np.ndarray) -> np.ndarray:
    """Points (n x 3) in the neutral frame -> body frame of a body at `pose`."""
    return (np.asarray(points) - [pose.x, pose.y, pose.z]) @ pose.rotation()


# --- joint limits ----------------------------------------------------------------------

JOINTS = ("coxa", "femur", "knee")


class JointLimitError(ValueError):
    """A foot target needs a joint beyond its limit (subclass of ValueError, like out of reach)."""

    def __init__(self, leg: int, joint: int, angle: float, lo: float, hi: float):
        self.leg, self.joint = leg, joint
        super().__init__(f"leg {leg} {JOINTS[joint]} needs {np.rad2deg(angle):.1f} deg, "
                         f"limit [{np.rad2deg(lo):.1f}, {np.rad2deg(hi):.1f}]")


@dataclass
class IKResult:
    q: np.ndarray                # (n_legs, 3) rad, within limits
    clamped: np.ndarray          # (n_legs, 3) bool, which joints were clipped


def solve_ik(g: Geometry, feet: np.ndarray, pose: BodyPose | None = None,
             mode: str = "clamp", margin: float = 0.0) -> IKResult:
    """IK for all legs with joint limits (g.limits shrunk by `margin` rad).

    feet: (n_legs x 3) foot targets, in the neutral frame when `pose` is given, else in the
    body frame. mode "clamp" clips angles to the limits and reports which; mode "raise"
    raises JointLimitError. Out-of-reach targets raise ValueError in both modes.
    """
    fb = neutral_to_body(pose, feet) if pose is not None else np.asarray(feet)
    q = body_ik(g, fb)
    if g.limits is None:
        return IKResult(q, np.zeros(q.shape, bool))
    lo, hi = g.limits[:, 0] + margin, g.limits[:, 1] - margin
    out = (q < lo) | (q > hi)
    if out.any() and mode == "raise":
        i, j = map(int, np.argwhere(out)[0])
        raise JointLimitError(i, j, q[i, j], lo[j], hi[j])
    if mode not in ("clamp", "raise"):
        raise ValueError(f"mode must be clamp or raise, got {mode!r}")
    return IKResult(np.clip(q, lo, hi), out)
