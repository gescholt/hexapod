"""Teleoperation controller: velocity command in, joint targets out.

No viewer or input-device code here, so it runs headless in tests. Each control tick:
  1. the raw command (vx, vy, wz) is rate-limited (no instant jumps from a stick flick);
  2. the gait band (duty factor beta, period T) is looked up from results/gait_table.csv
     by command speed. Shifting up is quick and may skip bands; shifting down waits
     BAND_HOLD so it does not chatter at a boundary. The speed fed to the gait is capped
     at what the current band was validated for (during a blend, the slower of the two),
     so the stride never exceeds a stride the gait table checked;
  3. a band change cross-fades foot targets from the old gait to the new over BLEND_TIME;
  4. when the command is ~zero the step height fades to zero, so the robot settles onto
     all six feet instead of marching in place;
  5. body height follows its setpoint at a limited rate;
  6. the body pose (roll, pitch, yaw, x/y shift) follows its setpoint at a limited rate;
     feet stay where the gait puts them, only the hub moves. While stepping the pose
     limits shrink to body_pose.walking_pose_frac (stride and pose share the reach);
  7. foot targets go through IK with joint limits (config/control.yaml, ik): "clamp"
     clips to the limits and counts it in limit_clamps; "raise" treats it like a target
     out of reach, which keeps the last joint angles and counts in ik_misses.

The gait table was computed for walking along +x. Using its bands for any direction is
an approximation: fine for driving around, not a validated table for sideways walking.
"""
from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from .gait import Gait, GaitParams, metachronal
from .config import Control, load_control
from .kinematics import BodyPose, Geometry, body_ik, solve_ik, stance_radius

ROOT = Path(__file__).resolve().parent.parent

BLEND_TIME = 0.4       # s, cross-fade between gait bands
BAND_HOLD = 0.3        # s, a slower band must be wanted this long before shifting down
UPSHIFT_HOLD = 0.05    # s, same for shifting up
BAND_SLACK = 1.05      # gait may run this much over a band's table speed
IDLE_SPEED = 0.005     # m/s equivalent below which the robot settles
LIFT_RATE = 3.0        # 1/s, how fast step height fades in/out
HEIGHT_RATE = 0.05     # m/s, body height change rate


@dataclass(frozen=True)
class Band:
    v: float          # target speed this row was chosen for, m/s
    beta: float
    period: float


def load_bands(path: Path = ROOT / "results" / "gait_table.csv") -> list[Band]:
    with path.open() as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"{path} has no rows; run analysis/gait_table.py")
    return [Band(float(r["v_target"]), float(r["beta"]), float(r["period"])) for r in rows]


@dataclass
class Limits:
    """Command limits. Defaults come from config/control.yaml (teleop, body_pose)."""
    v_max: float               # m/s, translational (also capped at the gait table top speed)
    wz_max: float              # rad/s
    accel: float               # m/s^2
    yaw_accel: float           # rad/s^2
    height_min: float          # m
    height_max: float          # m
    vy_frac: float = 1.0       # sideways speed cap as a fraction of v_max (the gait table is validated
                               # walking straight; sideways strides reach less far)

    @classmethod
    def from_control(cls, c: Control, v_table: float) -> "Limits":
        t = c.teleop
        return cls(min(t["v_max"], v_table), t["wz_max"], t["accel"], t["yaw_accel"],
                   c.pose.height_min, c.pose.height_max, float(t.get("vy_frac", 1.0)))


class TeleopController:
    def __init__(self, g: Geometry | None = None, params: dict | None = None,
                 bands: list[Band] | None = None, limits: Limits | None = None,
                 control: Control | None = None):
        self.g = g or Geometry.load()
        self.params = params or yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
        self.bands = bands or load_bands()
        self.control = control or load_control()
        self.lim = limits or Limits.from_control(self.control, max(b.v for b in self.bands))
        st = self.params["stance"]
        self.foot_reach = st["foot_reach"]
        self.foot_radius = stance_radius(self.g, self.foot_reach)   # mean centre -> foot, for scaling
        self.height = st["body_height"]
        self.height_target = self.height
        self.cmd = np.zeros(3)          # smoothed (vx, vy, wz)
        self.lift = 0.0
        self.band = self._band_for(0.0)
        self.gait = self._make(self.band)
        self.phase = 0.0                # cycles of the current gait
        self._want, self._want_t = self.band, 0.0
        self._old: tuple[Gait, float, Band] | None = None   # (gait, its phase, band) while blending
        self._blend = 1.0
        self.q = body_ik(self.g, self.gait.feet_phase(0.0, lift=0.0))
        self.ik_misses = 0
        self.limit_clamps = 0           # control ticks where a joint was clipped to its limit
        self.pose_target = np.zeros(5)  # roll, pitch, yaw (rad), x, y (m)
        self.pose_now = np.zeros(5)

    # ---------------------------------------------------------------- helpers
    def _make(self, b: Band) -> Gait:
        gp = GaitParams(period=b.period, beta=b.beta, phase=metachronal(self.g, b.beta),
                        step_height=self.params["gait"]["step_height"])
        return Gait(self.g, self.foot_reach, self.height, gp)

    def _band_for(self, speed: float) -> Band:
        """Smallest table row that covers `speed`; the fastest row above the table."""
        for b in self.bands:
            if b.v >= speed:
                return b
        return self.bands[-1]

    def speed_of(self, cmd: np.ndarray) -> float:
        """Equivalent foot speed: translation plus yaw at the foot circle."""
        return float(np.hypot(cmd[0], cmd[1]) + abs(cmd[2]) * self.foot_radius)

    # ---------------------------------------------------------------- public
    def set_height(self, h: float) -> None:
        self.height_target = float(np.clip(h, self.lim.height_min, self.lim.height_max))

    def set_body_pose(self, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0,
                      x: float = 0.0, y: float = 0.0) -> None:
        """Body tilt (rad) and shift (m) relative to the neutral stance, clipped to
        config/control.yaml body_pose limits. Feet stay planted; the hub moves."""
        self.pose_target = np.clip([roll, pitch, yaw, x, y], -self._pose_lim, self._pose_lim)

    @property
    def _pose_lim(self) -> np.ndarray:
        p = self.control.pose
        return np.array([p.max_roll, p.max_pitch, p.max_yaw, p.max_shift, p.max_shift])

    @property
    def body_pose(self) -> BodyPose:
        r, pch, yw, x, y = self.pose_now
        return BodyPose(x=x, y=y, roll=r, pitch=pch, yaw=yw)

    def step(self, dt: float, target: tuple[float, float, float]) -> np.ndarray:
        """Advance by dt with raw command target = (vx, vy, wz). Returns joints (6 x 3)."""
        lim = self.lim
        tgt = np.array(target, dtype=float)
        v = np.hypot(tgt[0], tgt[1])
        if v > lim.v_max:
            tgt[:2] *= lim.v_max / v
        tgt[1] = np.clip(tgt[1], -lim.vy_frac * lim.v_max, lim.vy_frac * lim.v_max)
        tgt[2] = np.clip(tgt[2], -lim.wz_max, lim.wz_max)

        # 1. rate limit
        dv = tgt - self.cmd
        step = np.array([lim.accel, lim.accel, lim.yaw_accel]) * dt
        self.cmd += np.clip(dv, -step, step)

        # 4. settle when idle: fade lift
        moving = self.speed_of(self.cmd) > IDLE_SPEED or self.speed_of(tgt) > IDLE_SPEED
        self.lift = float(np.clip(self.lift + (LIFT_RATE if moving else -LIFT_RATE) * dt, 0.0, 1.0))

        # 5. body height
        dh = np.clip(self.height_target - self.height, -HEIGHT_RATE * dt, HEIGHT_RATE * dt)
        self.height += dh

        # 2. band selection with persistence
        want = self._band_for(self.speed_of(self.cmd))
        if want != self._want:
            self._want, self._want_t = want, 0.0
        else:
            self._want_t += dt
        hold = UPSHIFT_HOLD if want.v > self.band.v else BAND_HOLD
        if want != self.band and self._want_t >= hold and self._old is None:
            # 3. start cross-fade
            self._old = (self.gait, self.phase, self.band)
            self.band, self.gait = want, self._make(want)
            self._blend = 0.0

        for gt in (self.gait, *(() if self._old is None else (self._old[0],))):
            gt.neutral[:, 2] = -self.height

        # advance phases (only while stepping, so a settled robot does not drift in phase)
        if self.lift > 0:
            self.phase += dt / self.gait.p.period
            if self._old is not None:
                og, oph, ob = self._old
                self._old = (og, oph + dt / og.p.period, ob)

        # cap the speed the gait sees at what the band(s) in use were validated for
        cap = BAND_SLACK * min(self.band.v, self._old[2].v if self._old else np.inf)
        s = self.speed_of(self.cmd)
        gcmd = self.cmd * (cap / s) if s > cap else self.cmd
        self.gait_cmd, self.gait_cap = gcmd.copy(), cap
        vx, vy, wz = gcmd
        feet = self.gait.feet_phase(self.phase, vx, vy, wz, lift=self.lift)
        if self._old is not None:
            self._blend = min(1.0, self._blend + dt / BLEND_TIME)
            og, oph, _ = self._old
            old = og.feet_phase(oph, vx, vy, wz, lift=self.lift)
            a = 0.5 - 0.5 * np.cos(np.pi * self._blend)
            feet = (1 - a) * old + a * feet
            if self._blend >= 1.0:
                self._old = None

        # 6. body pose, rate-limited toward its setpoint, limits shrunk while stepping
        p = self.control.pose
        scale = 1.0 - (1.0 - p.walking_frac) * self.lift
        want = np.clip(self.pose_target, -scale * self._pose_lim, scale * self._pose_lim)
        rate = np.array([p.rate] * 3 + [p.shift_rate] * 2) * dt
        self.pose_now += np.clip(want - self.pose_now, -rate, rate)
        self.pose_now = np.clip(self.pose_now, -scale * self._pose_lim, scale * self._pose_lim)

        # 7. IK with joint limits
        ik = self.control.ik
        try:
            res = solve_ik(self.g, feet, self.body_pose, mode=ik.joint_limit_mode, margin=ik.limit_margin)
        except ValueError:          # out of reach, or a limit in "raise" mode
            self.ik_misses += 1
        else:
            self.q = res.q
            self.limit_clamps += int(res.clamped.any())
        return self.q

    def status(self) -> dict:
        return {"vx": self.cmd[0], "vy": self.cmd[1], "wz": self.cmd[2],
                "beta": self.band.beta, "period": self.band.period, "height": self.height,
                "lift": self.lift, "blending": self._old is not None, "ik_misses": self.ik_misses,
                "limit_clamps": self.limit_clamps, "pose": self.pose_now.copy()}
