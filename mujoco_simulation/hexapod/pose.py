"""Body pose in the step executor's odom frame from the legs alone (no IMU, no camera).

Planted feet stay where they landed in odom (the executor latched them there), and the
measured joint angles say where each planted foot is relative to the body. Fitting the
rigid body motion that maps the measured feet onto their odom positions (Kabsch, >= 3
planted feet) gives the full body pose: x, y, z, roll, pitch, yaw. It sees what the
commands do not: the body lagging behind its command, sagging, and tilting.

Drift comes from where the feet are latched (xy = commanded landing spot, z = measured
height), from foot slip, and from servo position error under load. The planner and the
terrain map both live in odom, so drift only matters over the time between seeing a spot
and stepping on it.

No I/O, no MuJoCo: this runs next to the executor (on the Jetson or the board).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .kinematics import Geometry, leg_fk, leg_to_body


@dataclass
class Pose:
    R: np.ndarray            # body -> odom rotation (3x3)
    t: np.ndarray            # body origin (hub) in odom
    fitted: bool             # False: no usable support set; executor's level pose instead
    residual: float = 0.0    # m, RMS foot misfit

    def to_odom(self, p_body: np.ndarray) -> np.ndarray:
        return self.t + self.R @ np.asarray(p_body)

    def with_tilt(self, tilt: tuple[float, float]) -> "Pose":
        """The same position and heading with roll and pitch replaced (a fresher IMU
        reading, e.g. the one taken with a camera frame)."""
        yaw = np.arctan2(self.R[1, 0], self.R[0, 0])
        return Pose(rot_zyx(yaw, tilt[1], tilt[0]), self.t, self.fitted, self.residual)

    @property
    def rpy(self) -> np.ndarray:
        R = self.R
        return np.array([np.arctan2(R[2, 1], R[2, 2]), -np.arcsin(np.clip(R[2, 0], -1, 1)),
                         np.arctan2(R[1, 0], R[0, 0])])


def rigid_fit(B: np.ndarray, P: np.ndarray, w: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
    """R, t minimising sum w |R b + t - p|^2 (Kabsch, no reflection)."""
    w = np.ones(len(B)) if w is None else np.asarray(w, float)
    w = w / w.sum()
    cb, cp = w @ B, w @ P
    H = ((B - cb) * w[:, None]).T @ (P - cp)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    return R, cp - R @ cb


def rot_zyx(yaw: float, pitch: float, roll: float) -> np.ndarray:
    cz, sz, cy, sy, cx, sx = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch), np.cos(roll), np.sin(roll)
    return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
            @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))


def tilt_from_quat(q) -> tuple[float, float]:
    """(roll, pitch) of a (w, x, y, z) attitude quaternion: what an IMU's gravity vector gives."""
    w, x, y, z = q
    return (float(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))),
            float(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))))


def support_area(xy: np.ndarray) -> float:
    """Area of the polygon through the points taken in angle order round their centroid
    (the support polygon for feet round a hexapod)."""
    c = xy - xy.mean(0)
    v = c[np.argsort(np.arctan2(c[:, 1], c[:, 0]))]
    x, y = v[:, 0], v[:, 1]
    return float(0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def level_pose(odom: np.ndarray, body_z: float) -> Pose:
    c, s = np.cos(odom[2]), np.sin(odom[2])
    return Pose(np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]), np.array([odom[0], odom[1], body_z]), False)


class LegOdometry:
    """Leg odometry: keeps its own record of where each planted foot is (in its own fixed
    frame, which starts as the executor's odom frame), adds a foot when it lands at
    pose * measured foot, and fits the pose to the recorded feet still down.

    The executor's own latched heights cannot serve: it records them assuming a level body
    at its commanded height, so fitting the body to them just returns that assumption."""

    def __init__(self, g: Geometry, min_area: float = 0.004):
        """min_area: m^2, smallest support polygon trusted for a fit."""
        self.g, self.min_area = g, min_area
        self.feet: dict[int, np.ndarray] = {}
        self.pose: Pose | None = None
        self.fits = self.holds = 0

    def feet_body(self, q: np.ndarray) -> np.ndarray:
        """(6, 3) foot positions in the body frame from measured joint angles (6, 3)."""
        return np.array([leg_to_body(self.g, i, leg_fk(self.g, q[i])) for i in range(6)])

    def update(self, q: np.ndarray, down, odom: np.ndarray | None = None, body_z: float | None = None,
               tilt: tuple[float, float] | None = None) -> Pose:
        """q: measured joint angles (18 or 6x3); down: legs whose feet are planted and still
        (the executor's view); odom, body_z: the executor's pose, used once to start;
        tilt: (roll, pitch) from gravity (an IMU), rad. Without it roll and pitch come from
        the feet alone and random-walk: a wrong tilt tilts the map, the footholds and the
        next recorded feet, and on stairs it ran away (40 deg in 15 s)."""
        B = self.feet_body(np.asarray(q).reshape(6, 3))
        down = set(down)
        if self.pose is None:
            self.pose = level_pose(odom, body_z)
            if tilt is not None:
                self.pose = Pose(rot_zyx(odom[2], tilt[1], tilt[0]), self.pose.t, False)
            self.feet = {i: self.pose.to_odom(B[i]) for i in down}
            return self.pose
        self.feet = {i: p for i, p in self.feet.items() if i in down}
        legs = sorted(self.feet)
        if len(legs) >= 3 and support_area(np.array([self.feet[i][:2] for i in legs])) >= self.min_area:
            P = np.array([self.feet[i] for i in legs])
            R, t = rigid_fit(B[legs], P)
            if tilt is not None:                          # gravity fixes roll and pitch
                yaw = np.arctan2(R[1, 0], R[0, 0])
                R = rot_zyx(yaw, tilt[1], tilt[0])
                t = (P - B[legs] @ R.T).mean(0)
            res = float(np.sqrt(np.mean(np.sum((B[legs] @ R.T + t - P) ** 2, axis=1))))
            self.pose = Pose(R, t, True, res)
            self.fits += 1
        else:
            self.pose = Pose(self.pose.R, self.pose.t, False, self.pose.residual)   # hold
            self.holds += 1
        for i in down - set(self.feet):
            self.feet[i] = self.pose.to_odom(B[i])        # newly landed
        return self.pose


# ---------------------------------------------------------------- contact-aided EKF
def skew(v) -> np.ndarray:
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def so3_exp(w) -> np.ndarray:
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3) + skew(w)
    k = skew(np.asarray(w) / th)
    return np.eye(3) + np.sin(th) * k + (1 - np.cos(th)) * k @ k


GRAVITY = np.array([0.0, 0.0, -9.81])


class PoseEKF:
    """Contact-aided pose filter (Bloesch et al. 2012): state = body position p, velocity v,
    orientation R, gyro bias b, and the odom position of every planted foot. Error state:
    R = exp(dtheta) R_hat (dtheta in odom), the rest additive.

    Predict at the control rate with the IMU: R turns by the bias-corrected gyro, v by the
    accelerometer (rotated, gravity removed), p by v. Without an accelerometer the
    executor's commanded motion moves p instead (a weak prior: the body does not follow it
    when it stalls and lurches). Correct at each servo read: every planted foot measured in
    the body frame from joint angles, fk = R^T (d - p), and roll/pitch from the IMU's
    gravity direction. Planted feet stay put up to a slip random walk.

    The commanded motion is only as good as the gait: while the executor froze all joints on
    one unreachable foot (fixed since), the body stalled and lurched and every leg-based
    estimate picked up ~7 cm of forward error; with per-leg IK and the touchdown hold it is
    2-25 mm over 15 s. The accelerometer (use_acc) saw the lurch but did not remove it.

    Slip: a foot whose innovation fails the chi-square gate is not used, and is re-anchored
    where it now is (counted in `slips`). Heading comes from the gyro, its bias learned from
    the feet while they hold. update() is LegOdometry's call; imu() is the per-tick predict."""

    P_, V_, TH_, B_, F0 = 0, 3, 6, 9, 12       # state layout

    def __init__(self, g: Geometry, sigma_fk: float = 0.004, sigma_tilt_deg: float = 0.5,
                 sigma_acc: float = 0.3, sigma_v_cmd: float = 0.05, sigma_slip: float = 0.002,
                 sigma_gyro_dps: float = 0.6, sigma_bias_dps: float = 0.3, gate: float = 16.3,
                 use_acc: bool = False, few_feet: float = 1.0):
        """use_acc: predict with the accelerometer (imu()); off by default: in the sim it
        tracked the lurch but traded height error for forward error (z 5-12 mm against
        1-2 mm, x 66-86 against 68-80 mm over 15 s), so the commanded motion stays the
        prediction. few_feet: foot noise factor with fewer than 3 feet down. sigma_fk: m, foot position from joint angles (encoder steps, servo sag); sigma_acc:
        m/s^2 accelerometer noise and bias (velocity random walk per sqrt s); sigma_v_cmd:
        m/s, how far the body strays from its commanded motion (no accelerometer);
        sigma_slip: m/sqrt(s), a planted foot's random walk; gate: chi-square, 3 dof."""
        self.g = g
        self.s_fk, self.s_tilt, self.s_acc, self.s_vc = sigma_fk, np.deg2rad(sigma_tilt_deg), sigma_acc, sigma_v_cmd
        self.s_slip, self.s_gyro, self.s_bias, self.gate = sigma_slip, np.deg2rad(sigma_gyro_dps), np.deg2rad(sigma_bias_dps), gate
        self.pose: Pose | None = None
        self.legs: list[int] = []
        self.fits = self.holds = self.slips = 0
        self.last_odom = None
        self.inertial = False                      # an accelerometer has driven the prediction
        self.use_acc, self.few_feet = use_acc, few_feet

    def _start(self, odom, body_z, tilt):
        roll, pitch = tilt if tilt is not None else (0.0, 0.0)
        self.R = rot_zyx(odom[2], pitch, roll)
        self.p = np.array([odom[0], odom[1], body_z], float)
        self.v = np.zeros(3)
        self.b = np.zeros(3)
        self.d = np.zeros((0, 3))
        self.P = np.diag([1e-6] * 3 + [1e-4] * 3 + [self.s_tilt ** 2] * 2 + [1e-8] + [self.s_bias ** 2] * 3)
        self.last_odom = np.array([odom[0], odom[1], odom[2], body_z], float)

    def feet_body(self, q: np.ndarray) -> np.ndarray:
        return np.array([leg_to_body(self.g, i, leg_fk(self.g, q[i])) for i in range(6)])

    def _drop(self, k: int):
        a = self.F0 + 3 * k
        idx = np.r_[0:a, a + 3:self.P.shape[0]]
        self.P = self.P[np.ix_(idx, idx)]
        self.d = np.delete(self.d, k, axis=0)
        del self.legs[k]

    def _add(self, leg: int, fk_body: np.ndarray):
        Rf = self.R @ fk_body
        J = np.zeros((3, self.P.shape[0]))
        J[:, self.P_:self.P_ + 3] = np.eye(3)
        J[:, self.TH_:self.TH_ + 3] = -skew(Rf)
        Pdd = J @ self.P @ J.T + self.R @ (self.s_fk ** 2 * np.eye(3)) @ self.R.T
        Pxd = self.P @ J.T
        self.P = np.block([[self.P, Pxd], [Pxd.T, Pdd]])
        self.d = np.vstack([self.d, self.p + Rf])
        self.legs.append(leg)

    def _process(self, dt: float, F: np.ndarray, Q: np.ndarray):
        Q[self.B_:self.B_ + 3, self.B_:self.B_ + 3] += (1e-4 * self.s_bias) ** 2 * dt * np.eye(3)
        for k in range(len(self.legs)):
            a = self.F0 + 3 * k
            Q[a:a + 3, a:a + 3] += self.s_slip ** 2 * dt * np.eye(3)
        self.P = F @ self.P @ F.T + Q

    def imu(self, gyro, acc, dt: float):
        """Predict over dt (s) from one IMU sample: body rates (rad/s), specific force (m/s^2), body frame."""
        if self.pose is None or dt <= 0 or not self.use_acc:
            return
        n = self.P.shape[0]
        F, Q = np.eye(n), np.zeros((n, n))
        a_w = self.R @ np.asarray(acc) + GRAVITY
        self.p = self.p + self.v * dt + 0.5 * a_w * dt * dt
        self.v = self.v + a_w * dt
        F[self.P_:self.P_ + 3, self.V_:self.V_ + 3] = np.eye(3) * dt
        F[self.V_:self.V_ + 3, self.TH_:self.TH_ + 3] = -skew(self.R @ np.asarray(acc)) * dt
        F[self.TH_:self.TH_ + 3, self.B_:self.B_ + 3] = -self.R * dt
        self.R = self.R @ so3_exp((np.asarray(gyro) - self.b) * dt)
        Q[self.V_:self.V_ + 3, self.V_:self.V_ + 3] = self.s_acc ** 2 * dt * np.eye(3)
        Q[self.TH_:self.TH_ + 3, self.TH_:self.TH_ + 3] = (self.s_gyro * dt) ** 2 * np.eye(3)
        self._process(dt, F, Q)
        self.inertial = True

    def _predict_cmd(self, dt: float, gyro, odom, body_z):
        """No accelerometer: move by the executor's commanded motion since the last read."""
        n = self.P.shape[0]
        F, Q = np.eye(n), np.zeros((n, n))
        if gyro is not None:
            F[self.TH_:self.TH_ + 3, self.B_:self.B_ + 3] = -self.R * dt
            self.R = self.R @ so3_exp((np.asarray(gyro) - self.b) * dt)
            Q[self.TH_:self.TH_ + 3, self.TH_:self.TH_ + 3] = (self.s_gyro * dt) ** 2 * np.eye(3)
        if odom is not None:
            cur = np.array([odom[0], odom[1], odom[2], body_z], float)
            dl = cur - self.last_odom
            yaw = np.arctan2(self.R[1, 0], self.R[0, 0])
            c, s = np.cos(yaw - self.last_odom[2]), np.sin(yaw - self.last_odom[2])
            self.p = self.p + np.array([c * dl[0] - s * dl[1], s * dl[0] + c * dl[1], dl[3]])
            if gyro is None:
                self.R = rot_zyx(dl[2], 0, 0) @ self.R
            self.last_odom = cur
        Q[self.P_:self.P_ + 3, self.P_:self.P_ + 3] = self.s_vc ** 2 * dt * np.eye(3)
        self._process(dt, F, Q)

    def _inject(self, dx):
        self.p = self.p + dx[self.P_:self.P_ + 3]
        self.v = self.v + dx[self.V_:self.V_ + 3]
        self.R = so3_exp(dx[self.TH_:self.TH_ + 3]) @ self.R
        u, _, vt = np.linalg.svd(self.R)
        self.R = u @ vt
        self.b = self.b + dx[self.B_:self.B_ + 3]
        self.d = self.d + dx[self.F0:].reshape(-1, 3)

    def _correct(self, H, r, Rn):
        S = H @ self.P @ H.T + Rn
        K = np.linalg.solve(S, H @ self.P).T
        self._inject(K @ r)
        I_KH = np.eye(self.P.shape[0]) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ Rn @ K.T

    def update(self, q, down, odom=None, body_z=None, tilt=None, gyro=None, dt: float = 0.02) -> Pose:
        """One servo read: q measured joint angles, down = planted, still feet (executor's
        view), tilt = IMU (roll, pitch), rad. odom, body_z: the executor's pose (the start;
        then, with no accelerometer, its motion over dt as the prediction, gyro if given).
        dt: time since the last read (default one 50 Hz servo read)."""
        B = self.feet_body(np.asarray(q).reshape(6, 3))
        down = set(down)
        if self.pose is None:
            self._start(odom, body_z, tilt)
            for i in sorted(down):
                self._add(i, B[i])
            self.pose = Pose(self.R.copy(), self.p.copy(), False)
            return self.pose
        if not self.inertial and dt > 0:
            self._predict_cmd(dt, gyro, odom, body_z)
        for k in reversed(range(len(self.legs))):          # lifted feet leave the state
            if self.legs[k] not in down:
                self._drop(k)
        used = 0
        for k in reversed(range(len(self.legs))):          # feet: fk = R^T (d - p), slip gate
            i, a = self.legs[k], self.F0 + 3 * k
            dp = self.d[k] - self.p
            r = B[i] - self.R.T @ dp
            H = np.zeros((3, self.P.shape[0]))
            H[:, self.P_:self.P_ + 3] = -self.R.T
            H[:, self.TH_:self.TH_ + 3] = self.R.T @ skew(dp)
            H[:, a:a + 3] = self.R.T
            # under three feet nothing cross-checks them, and a lone foot is the one that slides
            # when the body lurches: trust it less
            Rn = (self.s_fk * (1.0 if len(self.legs) >= 3 else self.few_feet)) ** 2 * np.eye(3)
            S = H @ self.P @ H.T + Rn
            if float(r @ np.linalg.solve(S, r)) > self.gate:
                self.slips += 1
                self._drop(k)
                self._add(i, B[i])                          # re-anchor where it is now
                continue
            self._correct(H, r, Rn)
            used += 1
        if tilt is not None:                                # gravity: roll and pitch
            def rp(dth):
                return Pose(so3_exp(dth) @ self.R, self.p, True).rpy[:2]
            z0 = rp(np.zeros(3))
            H = np.zeros((2, self.P.shape[0]))
            for ax in range(3):
                e = np.zeros(3)
                e[ax] = 1e-6
                H[:, self.TH_ + ax] = (rp(e) - z0) / 1e-6
            r = (np.asarray(tilt) - z0 + np.pi) % (2 * np.pi) - np.pi
            self._correct(H, r, self.s_tilt ** 2 * np.eye(2))
        for i in sorted(down - set(self.legs)):            # newly landed
            self._add(i, B[i])
        self.fits += used >= 3
        self.holds += used < 3
        self.pose = Pose(self.R.copy(), self.p.copy(), used >= 3)
        return self.pose


def _rot_log(R: np.ndarray) -> np.ndarray:
    """Rotation vector of R (angle < pi)."""
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    a = np.arccos(c)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return w / 2 if a < 1e-9 else w * a / (2 * np.sin(a))


def _rot_exp(w: np.ndarray) -> np.ndarray:
    a = float(np.linalg.norm(w))
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    if a < 1e-12:
        return np.eye(3) + K
    return np.eye(3) + np.sin(a) / a * K + (1 - np.cos(a)) / a ** 2 * K @ K


class PoseHistory:
    """Recent timestamped poses (R, p), each with an optional payload (e.g. the joint angles
    read at that time), to look up where the robot was when a sensor sampled: a camera
    frame arrives tens of ms after its exposure, while the body rocks ~1.6 deg per 20 ms.
    `at(t)` interpolates the pose (linear in position, geodesic in rotation) and returns the
    payload of the latest sample at or before t. Outside the stored span it clamps."""

    def __init__(self, keep: float = 1.0):
        self.keep = keep
        self.t: list[float] = []
        self.items: list[tuple[np.ndarray, np.ndarray, object]] = []

    def add(self, t: float, R: np.ndarray, p: np.ndarray, payload=None) -> None:
        if self.t and t <= self.t[-1]:
            self.t.pop()
            self.items.pop()
        self.t.append(float(t))
        self.items.append((np.array(R, float), np.array(p, float), payload))
        while self.t[-1] - self.t[0] > self.keep:
            self.t.pop(0)
            self.items.pop(0)

    def at(self, t: float) -> tuple[np.ndarray, np.ndarray, object]:
        if not self.t:
            raise LookupError("empty pose history")
        k = int(np.searchsorted(self.t, t, side="right"))
        if k == 0:
            return self.items[0]
        if k == len(self.t):
            return self.items[-1]
        t0, t1 = self.t[k - 1], self.t[k]
        (R0, p0, pay), (R1, p1, _) = self.items[k - 1], self.items[k]
        a = (t - t0) / (t1 - t0)
        return R0 @ _rot_exp(a * _rot_log(R0.T @ R1)), p0 + a * (p1 - p0), pay
