"""What the robot can read, at the rates and resolution it reads it: the controller's only view.

    sens = Sensors(m)                     # params.yaml `sensors`
    pol = sensed_policy(lambda t, obs: ..., sens)
    rollout(m, pol, t_end)

The simulator knows exact contact forces and joint torques every 2 ms; the robot does not.
Controllers that are meant to run on the robot take an `Obs` from here and never the MjData:

  joints   present position of all 18 servos at 50 Hz, quantised to 4096 ticks per turn
           (dxlTask). Present load ("inferred", no current sensor) for one servo per
           20 ms cycle, so each servo every 0.36 s, in 0.1 % steps of max torque, noisy.
  feet     Robotic Finger Sensor v2 per foot, polled at 50 Hz: VCNL4040 proximity (counts
           rise as the ground nears; ray straight down from the foot) and LPS25HB pressure
           under rubber (pressure delta ~ foot force). The pressure chip is configured for a
           12.5 Hz output rate, so the same value is polled about four times: touchdown shows
           20-100 ms late. Raw readings go through ContactEstimator, which reproduces the
           firmware's contact state machine (AIR NEAR TOUCH LOADED RELEASE STALE FAULT).
  imu      only with imu=True (whether the robot has one is open): body quaternion and gyro
           at the control rate, with noise.

Rates and resolutions are firmware facts; gains, noise and contact thresholds are our
guesses (params.yaml says which).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import mujoco
import numpy as np
import yaml

from hexapod.contact import Contact  # noqa: F401  (re-exported)

ROOT = Path(__file__).resolve().parent.parent
N_LEGS, N_JOINTS = 6, 18
ATM_HPA = 1013.25
RAY_LIFT = 0.03         # m, proximity ray starts this far above the foot tip


@dataclass
class EstimatorParams:
    near: int                 # proximity counts
    touch: int                # pressure delta counts
    load: int
    debounce: int = 2
    stale_ms: float = 200.0
    fault_limit: int = 5
    baseline_track: int = 1   # counts per update while unloaded
    release_frac: float = 0.5  # release threshold = touch * this


def estimator_params(P: dict) -> EstimatorParams:
    """Contact state machine thresholds in sensor counts from params.yaml `sensors.foot`
    (ours, as forces and distances, until the robot's calibrated values are known)."""
    f = P["sensors"]["foot"]
    c_per_n = f["pressure_hpa_per_n"] * f["pressure_counts_per_hpa"]
    d0 = f["proximity_d0_mm"] / 1000
    near = f["proximity_full_counts"] * (d0 / (f["near_mm"] / 1000 + d0)) ** 2
    return EstimatorParams(near=int(near), touch=int(f["touch_n"] * c_per_n), load=int(f["load_n"] * c_per_n),
                           debounce=f["debounce"], stale_ms=f["stale_ms"])


class ContactEstimator:
    """Per-foot contact state from raw (proximity, pressure) samples. Same behaviour as the
    firmware's sensors::ContactEstimator (debounced counters, hysteresis, release needs the
    proximity to say "not near", baseline drifts only while unloaded, STALE on silence)."""

    def __init__(self, p: EstimatorParams, baselines: np.ndarray):
        self.p = p
        self.baseline = np.asarray(baselines, dtype=np.int64).copy()
        self.state = np.full(N_LEGS, Contact.AIR, dtype=np.int8)
        self.touch_n = np.zeros(N_LEGS, int)
        self.load_n = np.zeros(N_LEGS, int)
        self.release_n = np.zeros(N_LEGS, int)
        self.fault_n = np.zeros(N_LEGS, int)
        self.last_ok = np.full(N_LEGS, -np.inf)
        self.delta = np.zeros(N_LEGS, np.int64)
        self.near = np.zeros(N_LEGS, bool)

    def update(self, leg: int, proximity: int, pressure: int, now_ms: float, ok: bool = True) -> None:
        p, C = self.p, Contact
        if not ok:
            self.fault_n[leg] += 1
            if self.fault_n[leg] >= p.fault_limit:
                self.state[leg] = C.FAULT
            return
        self.fault_n[leg], self.last_ok[leg] = 0, now_ms
        delta = int(pressure) - int(self.baseline[leg])
        near = proximity >= p.near
        self.delta[leg], self.near[leg] = delta, near
        release_th = int(p.touch * p.release_frac)
        if delta >= p.touch:
            self.touch_n[leg] += 1
            self.release_n[leg] = 0
        else:
            self.touch_n[leg] = 0
        self.load_n[leg] = self.load_n[leg] + 1 if delta >= p.load else 0
        self.release_n[leg] = self.release_n[leg] + 1 if (delta <= release_th and not near) else 0

        loaded, touched, released = (self.load_n[leg] >= p.debounce, self.touch_n[leg] >= p.debounce,
                                     self.release_n[leg] >= p.debounce)
        s = C(self.state[leg])
        if s in (C.AIR, C.STALE, C.FAULT, C.NEAR):
            nxt = C.LOADED if loaded else C.TOUCH if touched else C.NEAR if near else C.AIR
        elif s == C.TOUCH:
            nxt = C.LOADED if loaded else C.RELEASE if released else C.TOUCH
        elif s == C.LOADED:
            nxt = C.RELEASE if released else C.LOADED
        else:   # RELEASE
            nxt = C.LOADED if loaded else C.TOUCH if touched else C.NEAR if near else C.AIR
        self.state[leg] = nxt
        if nxt in (C.AIR, C.NEAR) and p.baseline_track:
            self.baseline[leg] += int(np.sign(int(pressure) - int(self.baseline[leg]))) * p.baseline_track

    def tick(self, now_ms: float) -> None:
        stale = (self.state != Contact.FAULT) & np.isfinite(self.last_ok) & (now_ms - self.last_ok >= self.p.stale_ms)
        self.state[stale] = Contact.STALE

    @property
    def loaded(self) -> np.ndarray:
        return self.state == Contact.LOADED

    @property
    def touching(self) -> np.ndarray:
        return (self.state == Contact.TOUCH) | (self.state == Contact.LOADED)


class FirmwareContactEstimator:
    """The firmware's own sensors::ContactEstimator (C++, sim/firmware.py) behind the same
    interface as ContactEstimator. Uses the firmware's ContactParams defaults (two-sample
    debounce, release at half the touch threshold, 200 ms stale, 5 faults); thresholds and
    baselines come from the caller as for the Python one."""

    def __init__(self, p: EstimatorParams, baselines: np.ndarray):
        from sim.firmware import Firmware

        self.p = p
        self.fw = Firmware()
        self.fw.contact_configure(np.asarray(baselines).round().astype(np.int64), p.near, p.touch, p.load)
        self.state = np.full(N_LEGS, Contact.AIR, dtype=np.int8)
        self.delta = np.zeros(N_LEGS, np.int64)

    def _read(self) -> None:
        st, d, _ = self.fw.contact_read()
        self.state[:], self.delta[:] = st, d

    def update(self, leg: int, proximity: int, pressure: int, now_ms: float, ok: bool = True) -> None:
        self.fw.contact_update(leg, int(min(proximity, 0xFFFF)), int(pressure), int(now_ms), ok)
        self._read()

    def tick(self, now_ms: float) -> None:
        self.fw.contact_tick(int(now_ms))
        self._read()

    @property
    def loaded(self) -> np.ndarray:
        return self.state == Contact.LOADED

    @property
    def touching(self) -> np.ndarray:
        return (self.state == Contact.TOUCH) | (self.state == Contact.LOADED)


ESTIMATORS = {"python": ContactEstimator, "firmware": FirmwareContactEstimator}


@dataclass
class Obs:
    """One control tick's worth of what the robot knows. Times in s (sim clock)."""
    t: float
    q: np.ndarray                 # (18,) present positions, rad, last 50 Hz read
    q_t: float                    # when that read happened
    load: np.ndarray              # (18,) present load, fraction of max torque (NaN: not read yet)
    load_t: np.ndarray            # (18,) when each was read
    contact: np.ndarray           # (6,) Contact states
    pressure_delta: np.ndarray    # (6,) counts above baseline
    proximity: np.ndarray         # (6,) counts
    goal: np.ndarray | None = None        # (18,) last commanded positions (the controller's own)
    quat: np.ndarray | None = None        # body orientation (w, x, y, z), only with an IMU
    gyro: np.ndarray | None = None
    acc: np.ndarray | None = None         # specific force (m/s^2, body frame), only with an IMU
    extra: dict = field(default_factory=dict)


class Sensors:
    def __init__(self, m: mujoco.MjModel, params: dict | None = None, seed: int = 0, imu: bool = False,
                 estimator: str = "python"):
        """estimator: "python" (ContactEstimator, our re-implementation) or "firmware" (the
        robot's own C++ state machine in the loop, sim/firmware.py)."""
        self.estimator = estimator
        P = params or yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
        self.m, self.P, self.imu = m, P, imu
        self.tilt_bias = None
        if imu:
            b = np.deg2rad(float(P["sensors"]["imu"].get("tilt_bias_deg", 0.0)))
            rp = np.random.default_rng(seed + 7919).normal(0, b, 2)
            self.tilt_bias = np.zeros(4)
            mujoco.mju_euler2Quat(self.tilt_bias, np.array([rp[0], rp[1], 0.0]), "xyz")
            im = P["sensors"]["imu"]
            self.gyro_bias = np.random.default_rng(seed + 104729).normal(0, np.deg2rad(float(im.get("gyro_bias_dps", 0.0))), 3)
            self.gyro_noise = np.deg2rad(float(im.get("gyro_noise_dps", 0.0)))
            self.acc_bias = np.random.default_rng(seed + 1299709).normal(0, float(im.get("accel_bias", 0.0)), 3)
            self.acc_noise = float(im.get("accel_noise", 0.0))
        s, f = P["sensors"]["servo"], P["sensors"]["foot"]
        self.rng = np.random.default_rng(seed)
        self.tick_rad = 2 * np.pi / s["position_ticks"]
        self.q_dt, self.load_rr, self.load_units = 1 / s["position_hz"], s["load_round_robin"], s["load_units"]
        self.load_noise, self.stall = s["load_noise"], P["servo"]["torque_limit"]
        self.poll_dt, self.odr_dt = 1 / f["poll_hz"], 1 / f["pressure_odr_hz"]
        self.cph = f["pressure_counts_per_hpa"]
        self.c_per_n = f["pressure_hpa_per_n"] * self.cph
        self.p_noise = f["pressure_noise_hpa"] * self.cph
        self.prox_full, self.prox_d0, self.prox_noise = f["proximity_full_counts"], f["proximity_d0_mm"] / 1000, f["proximity_noise"]
        self.est_params = estimator_params(P)
        self.touch_adr = np.array([m.sensor(f"foot{i}_touch").adr[0] for i in range(N_LEGS)])
        self.foot_site = np.array([m.site(f"foot{i}").id for i in range(N_LEGS)])
        self.foot_body = m.site_bodyid[self.foot_site].copy()
        self.reset()

    def proximity_counts(self, gap: float) -> float:
        """Noise-free VCNL4040 counts with the ground `gap` metres below the foot."""
        return self.prox_full * (self.prox_d0 / (max(gap, 0.0) + self.prox_d0)) ** 2

    def reset(self) -> None:
        rng = self.rng
        self.pressure_base = (ATM_HPA + rng.normal(0, 2, N_LEGS)) * self.cph   # per-chip offset
        self.est = ESTIMATORS[self.estimator](self.est_params, self.pressure_base.round())
        self.odr_phase = rng.uniform(0, self.odr_dt, N_LEGS)
        self.p_held = self.pressure_base.copy()
        self.p_next = self.odr_phase.copy()
        self.next_q = self.next_poll = 0.0
        self.rr = 0
        self.q = np.zeros(N_JOINTS)
        self.q_t = -np.inf
        self.load = np.full(N_JOINTS, np.nan)
        self.load_t = np.full(N_JOINTS, -np.inf)
        self.prox = np.zeros(N_LEGS)
        self.goal = None

    # ---------------------------------------------------------------- raw sensor physics
    def foot_force(self, d: mujoco.MjData) -> np.ndarray:
        """True normal force on each foot (the sim's touch sensor), N. For tests and probes."""
        return d.sensordata[self.touch_adr].copy()

    def ground_gap(self, d: mujoco.MjData) -> np.ndarray:
        """Height of each foot tip (the foot site) above the world straight below, m; <= 0
        in contact. The ray starts RAY_LIFT above the tip so a foot pressed slightly into
        the ground still finds it; the foot's own body is excluded."""
        gaps = np.full(N_LEGS, np.inf)
        gid = np.zeros(1, np.int32)
        down = np.array([0.0, 0.0, -1.0])
        for i in range(N_LEGS):
            p = d.site_xpos[self.foot_site[i]] + [0.0, 0.0, RAY_LIFT]
            dist = mujoco.mj_ray(self.m, d, p, down, None, 1, int(self.foot_body[i]), gid)
            if dist >= 0 and self.m.geom_bodyid[gid[0]] == 0:
                gaps[i] = dist - RAY_LIFT
        return gaps

    def _sample_feet(self, d, t):
        F = self.foot_force(d)
        due = t >= self.p_next - 1e-9                   # pressure chip has a new conversion
        if due.any():
            fresh = self.pressure_base + self.c_per_n * F + self.rng.normal(0, self.p_noise, N_LEGS)
            self.p_held[due] = fresh[due]
            self.p_next[due] += self.odr_dt * np.ceil((t - self.p_next[due] + 1e-9) / self.odr_dt)
        gap = self.ground_gap(d)
        prox = np.array([self.proximity_counts(g) for g in gap]) + self.rng.normal(0, self.prox_noise, N_LEGS)
        self.prox = np.clip(prox, 0, 65535).round()
        for i in range(N_LEGS):
            self.est.update(i, int(self.prox[i]), int(round(self.p_held[i])), 1000 * t)

    # ---------------------------------------------------------------- per control tick
    def update(self, d: mujoco.MjData, goal: np.ndarray | None = None) -> Obs:
        t = d.time
        if t >= self.next_q - 1e-9:                     # dxl cycle: positions + one load
            self.q = np.round(d.qpos[7:] / self.tick_rad) * self.tick_rad
            self.q_t = t
            j = self.rr % self.load_rr
            tau = d.actuator_force[j] / self.stall + self.rng.normal(0, self.load_noise)
            self.load[j] = np.clip(np.round(tau * self.load_units), -self.load_units, self.load_units) / self.load_units
            self.load_t[j] = t
            self.rr += 1
            self.next_q += self.q_dt
        if t >= self.next_poll - 1e-9:                  # i2c cycle: all feet
            self._sample_feet(d, t)
            self.next_poll += self.poll_dt
        self.est.tick(1000 * t)
        if goal is not None:
            self.goal = np.asarray(goal).ravel().copy()
        obs = Obs(t=t, q=self.q.copy(), q_t=self.q_t, load=self.load.copy(), load_t=self.load_t.copy(),
                  contact=self.est.state.copy(), pressure_delta=self.est.delta.copy(), proximity=self.prox.copy(),
                  goal=None if self.goal is None else self.goal.copy())
        if self.imu:
            q = d.qpos[3:7]
            if self.tilt_bias is not None:            # fixed roll/pitch bias: q * small rotation
                q = np.zeros(4)
                mujoco.mju_mulQuat(q, d.qpos[3:7], self.tilt_bias)
            obs.quat = q + self.rng.normal(0, 0.002, 4)
            obs.quat /= np.linalg.norm(obs.quat)
            obs.gyro = (d.sensordata[self.m.sensor("body_gyro").adr[0]:][:3] + self.gyro_bias
                        + self.rng.normal(0, self.gyro_noise, 3))
            obs.acc = (d.sensordata[self.m.sensor("body_acc").adr[0]:][:3] + self.acc_bias
                       + self.rng.normal(0, self.acc_noise, 3))     # specific force, body frame
        return obs


def sensed_policy(fn: Callable[[float, Obs], np.ndarray], sensors: Sensors,
                  log: list | None = None) -> Callable[[float, mujoco.MjData], np.ndarray]:
    """A rollout policy that sees only Obs. Optional `log` collects (obs, truth) per tick for
    tests and analysis (truth = true foot forces and ground gaps)."""
    def policy(t, d):
        obs = sensors.update(d)
        u = np.asarray(fn(t, obs)).ravel()
        sensors.goal = u.copy()
        if log is not None:
            log.append((obs, {"force": sensors.foot_force(d), "gap": sensors.ground_gap(d), "q": d.qpos[7:].copy()}))
        return u
    return policy


class DepthNoise:
    """Stereo depth errors on a rendered (exact) depth image, from params.yaml sensors.depth:
    range noise sigma = k z^2 correlated over blobs, flying pixels at depth edges (a mix of
    the near and far side), dropouts, and a minimum range. Depth 0 = no reading."""

    def __init__(self, params: dict | None = None, seed: int = 0, scale: float = 1.0):
        """scale: the image is rendered at this fraction of the camera's resolution."""
        p = (params or yaml.safe_load((ROOT / "model" / "params.yaml").read_text()))["sensors"]["depth"]
        self.k, self.blob = float(p["sigma_k"]), int(round(p["blob_px"] * scale))
        self.flying, self.dropout, self.min_range = float(p["flying_frac"]), float(p["dropout"]), float(p["min_range"])
        self.rng = np.random.default_rng(seed)

    def __call__(self, depth: np.ndarray) -> np.ndarray:
        import cv2
        h, w = depth.shape
        rng, b = self.rng, max(1, self.blob)
        coarse = rng.standard_normal(((h + b - 1) // b + 1, (w + b - 1) // b + 1)).astype(np.float32)
        blob = cv2.resize(coarse, (w, h), interpolation=cv2.INTER_LINEAR)
        blob /= blob.std() + 1e-9
        out = depth + self.k * depth ** 2 * blob
        # flying pixels: where a neighbour is >2 cm away in depth, read somewhere in between
        nb = np.maximum(np.abs(np.diff(depth, axis=0, prepend=depth[:1])), np.abs(np.diff(depth, axis=1, prepend=depth[:, :1])))
        far = np.maximum(np.maximum(np.roll(depth, 1, 0), np.roll(depth, -1, 0)), np.maximum(np.roll(depth, 1, 1), np.roll(depth, -1, 1)))
        edge = (nb > 0.02) & (rng.random((h, w)) < self.flying)
        mix = rng.random((h, w))
        out = np.where(edge, depth + mix * (far - depth), out)
        out[(rng.random((h, w)) < self.dropout) | (depth < self.min_range)] = 0.0
        return out
