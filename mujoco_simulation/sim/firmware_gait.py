"""The builder's firmware gait engine in the sim: the Mark III tripod keyframe table and
the body twist it walks with.

Re-implements firmware/openrb150/src/gait/gait_engine.cpp (commit in params.yaml):
  - 8 keyframes per cycle, one per step period, linear interpolation between them; the
    step period follows the speed setting (speed_x255: 0 -> 120 ms, 128 -> 80 ms,
    255 -> 60 ms);
  - relative keyframe r = (step + 8 - origin[leg]) % 8 with origin {5,1,5,1,5,1};
    r = 0 top of swing (lift 1, longitudinal 0), r = 1 (lift 0.5, +0.5), r = 2..6 on the
    ground sweeping +0.5 -> -0.5 stride, r = 7 (lift 0.5, -0.5);
  - footAt(): foot = Rz(wz * yaw_travel * lon) home + (vx, vy) * stride * lon, z = home +
    step_height * lift, with the twist normalised to [-1, 1] (forward, left, yaw CCW; the
    controller maps the operator frame to their body frame B, ours is the operator frame)
    and yaw_travel = the GaitShape yaw stroke (YawStrokeDeg, default 20 deg, gait_shape.h),
    independent of the stride since Vitor's e73789b;
  - the gait clock only runs while some twist component is non-zero; at zero twist every
    foot goes straight to home.
So a foot sweeps one stride in 4 step periods: v = vx * stride / (4 * step_period), and
yaw rate = wz * yaw_travel / (4 * step_period).

Not modelled: the controller's command shaper (rate limits on the twist), the 5% reach
margin of clampToReach (our IK clamps at the joint limits instead), and the arming ramp.
"""
from __future__ import annotations

import numpy as np

STEPS, DIVISOR, ORIGIN = 8, 4, (5, 1, 5, 1, 5, 1)      # firmware kTripod
YAW_STROKE = np.radians(20.0)                           # rad, GaitShape YawStrokeDeg default
STEP_MS = (60.0, 80.0, 120.0)                           # kMin/kNeutral/kMaxStepPeriodMs
SAFE_MIN_STEP_MS = 80.0                                 # kSafeMinStepPeriodMs (servo-safe floor)
STROKE_CAP_MM = (30.0, 60.0)                            # kStrokeCapAtSafeMinMm / kStrokeCapAtMaxPeriodMm


def keyframe(leg: int, step: int) -> tuple[float, float]:
    """(longitudinal, lift) of `leg` at 1-based keyframe `step` (firmware keyframe())."""
    r = (step + STEPS - ORIGIN[leg]) % STEPS
    if r == 0:
        return 0.0, 1.0
    if r == 1:
        return 0.5, 0.5
    if r == 2:
        return 0.5, 0.0
    if r == STEPS - 1:
        return -0.5, 0.5
    return 0.5 - (r - 2) / DIVISOR, 0.0


# Swing shapes for the smooth-path variants: (longitudinal, lift) at swing fraction u in
# [0, 1]. Longitudinal goes -0.5 -> +0.5 (one stride), lift 0 -> 1 -> 0. The stance half is
# the same in every variant (constant speed, -1 stride per 4 step periods = -1 per unit u).
def _hermite(u: float) -> float:
    """Cubic from -0.5 to +0.5 whose slope at both ends equals the stance slope (-1 per u):
    no velocity jump at lift-off or touchdown."""
    h00, h10, h01, h11 = 2 * u**3 - 3 * u**2 + 1, u**3 - 2 * u**2 + u, -2 * u**3 + 3 * u**2, u**3 - u**2
    return -0.5 * h00 + 0.5 * h01 - 1.0 * (h10 + h11)


SWING = {
    "cosine": lambda u: (-0.5 + 0.5 * (1 - np.cos(np.pi * u)), np.sin(np.pi * u)),
    "cosine-sin2": lambda u: (-0.5 + 0.5 * (1 - np.cos(np.pi * u)), np.sin(np.pi * u) ** 2),
    "matched": lambda u: (_hermite(u), np.sin(np.pi * u) ** 2),
    "linear": lambda u: (-0.5 + u, np.sin(np.pi * u)),
}
PATHS = ("firmware", *SWING)


def leg_state(leg: int, t: float, tau: float, path: str = "firmware") -> tuple[float, float]:
    """(longitudinal, lift) of `leg` at time t. "firmware" = the keyframe table with linear
    interpolation; other paths keep its timing (keyframe r at relative phase r, stance on
    r = 2..6) and replace the swing (r = 6 -> 2) with a smooth shape from SWING."""
    phase = (t / tau) % STEPS
    if path == "firmware":
        cur = int(np.floor(phase)) + 1
        nxt = 1 if cur == STEPS else cur + 1
        a = phase - np.floor(phase)
        l0, h0 = keyframe(leg, cur)
        l1, h1 = keyframe(leg, nxt)
        return l0 + (l1 - l0) * a, h0 + (h1 - h0) * a
    rho = (phase + 1 - ORIGIN[leg]) % STEPS              # keyframe r sits at rho = r
    if 2 <= rho <= 6:
        return 0.5 - (rho - 2) / DIVISOR, 0.0
    u = ((rho - 6) % STEPS) / 4.0
    return SWING[path](u)


def step_period(speed_x255: int) -> float:
    """Step period, s, for the firmware's speed setting (stepPeriodMs())."""
    s, neutral = speed_x255 / 255.0, 128.0 / 255.0
    lo, mid, hi = STEP_MS
    ms = hi - (hi - mid) * (s / neutral) if s <= neutral else mid - (mid - lo) * ((s - neutral) / (1 - neutral))
    return max(ms, SAFE_MIN_STEP_MS) / 1000.0


def stroke_cap(tau: float) -> float:
    """Largest translation stroke, m, at step period tau (translationStrokeCapMm())."""
    u = min(max((tau * 1000.0 - SAFE_MIN_STEP_MS) / (STEP_MS[2] - SAFE_MIN_STEP_MS), 0.0), 1.0)
    return (STROKE_CAP_MM[0] + (STROKE_CAP_MM[1] - STROKE_CAP_MM[0]) * u) / 1000.0


def yaw_travel(stride: float) -> float:
    """Body yaw swept per gait cycle at full yaw command, rad. The firmware no longer derives
    it from the stride (`stride` is kept so callers need not change)."""
    del stride
    return float(YAW_STROKE)


def expected_twist(twist, stride: float, tau: float) -> tuple[float, float, float]:
    """(vx m/s, vy m/s, wz rad/s) the gait would give with feet that never slip."""
    vx, vy, wz = np.clip(np.asarray(twist, float), -1, 1)
    return vx * stride / (DIVISOR * tau), vy * stride / (DIVISOR * tau), wz * yaw_travel(stride) / (DIVISOR * tau)


class FirmwareGait:
    """Twist-driven firmware tripod: foot targets in our body frame (x forward, y left).

    home: (6, 3) neutral feet; stride, step_height in m; tau = step period (step_period())."""

    def __init__(self, home: np.ndarray, stride: float = 0.060, step_height: float = 0.030,
                 tau: float = 0.080):
        self.home, self.stride, self.step_h, self.tau = np.asarray(home, float), stride, step_height, tau
        self.phase_t = 0.0                    # gait clock, s (runs only while commanded)
        self.lon = np.zeros(len(self.home))
        self.lift = np.zeros(len(self.home))

    def feet(self, dt: float, twist) -> np.ndarray:
        vx, vy, wz = np.clip(np.asarray(twist, float), -1, 1)
        if max(abs(vx), abs(vy), abs(wz)) <= 0.0:
            self.lon[:], self.lift[:] = 0.0, 0.0
            return self.home.copy()
        stroke = self.stride * np.hypot(vx, vy)
        cap = stroke_cap(self.tau)
        if stroke > cap:                      # firmware twist_scale_: whole twist, keeps curve radius
            k = cap / stroke
            vx, vy, wz = vx * k, vy * k, wz * k
        self.phase_t += dt
        out = self.home.copy()
        yt = yaw_travel(self.stride)
        for leg in range(len(out)):
            lon, lift = leg_state(leg, self.phase_t, self.tau)
            self.lon[leg], self.lift[leg] = lon, lift
            a = wz * yt * lon
            c, s = np.cos(a), np.sin(a)
            hx, hy = self.home[leg, :2]
            out[leg, 0] = c * hx - s * hy + vx * self.stride * lon
            out[leg, 1] = s * hx + c * hy + vy * self.stride * lon
            out[leg, 2] = self.home[leg, 2] + self.step_h * lift
        return out
