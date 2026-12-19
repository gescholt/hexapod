"""How a run is stepped and measured: the one MuJoCo loop every sim script uses.

    res = rollout(model(scene), policy, t_end, probes=[Progress(), Torque(), Tilt(), Margin()])

Timing is the robot's: joint targets are set at CTRL_HZ (100 Hz, the firmware control task),
held between ticks; physics runs at the model's timestep (2 ms). After `settle` seconds of
standing the policy is called with the time since walking started. Probes sample every
physics step from `t_meas` on (the steady-state window) and report flat metrics.

A policy is any callable (t, d) -> 18 joint targets. Robot-side controllers in hexapod/
never see MuJoCo; the small adapters below turn them into policies.

Kept CPU-only and per-run on purpose: one rollout is ~250x real time on one core, and
experiments scale out over runs (sim/runner.py), not inside one.
"""
from __future__ import annotations

from typing import Callable, Protocol

import mujoco
import numpy as np

from hexapod.stability import margin
from sim.servo import ServoIO

CTRL_HZ = 100            # firmware control task rate
SETTLE = 0.5             # s standing before the policy starts
FALL_Z = 0.06            # m, hub height that counts as fallen
LOG_EVERY = 10           # physics steps between tilt/margin samples (50 Hz)
N_LEGS = 6

Policy = Callable[[float, mujoco.MjData], np.ndarray]


class Probe(Protocol):
    def sample(self, m: mujoco.MjModel, d: mujoco.MjData, step: int) -> None: ...
    def result(self, m: mujoco.MjModel, d: mujoco.MjData) -> dict: ...


def rpy(d: mujoco.MjData) -> tuple[float, float, float]:
    w, x, y, z = d.qpos[3:7]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def tilt_deg(d: mujoco.MjData) -> float:
    roll, pitch, _ = rpy(d)
    return float(np.rad2deg(max(abs(roll), abs(pitch))))


# ---------------------------------------------------------------- probes (steady-state window)
class Progress:
    """Speed along x and sideways drift over the window."""
    def __init__(self):
        self.x0 = None

    def sample(self, m, d, step):
        if self.x0 is None:
            self.x0 = (d.time, d.qpos[0], d.qpos[1])

    def result(self, m, d):
        if self.x0 is None:
            return {}
        dt = d.time - self.x0[0]
        return {"v_sim": (d.qpos[0] - self.x0[1]) / dt, "drift_y": (d.qpos[1] - self.x0[2]) / dt}


class Torque:
    """Actuator torque: peak, 95th percentile, fraction of time at the limit, peak per joint."""
    def __init__(self, limit: float):
        self.limit, self.taus, self.by_joint = limit, [], []

    def sample(self, m, d, step):
        f = np.abs(d.actuator_force)
        self.taus.append(f.max())
        self.by_joint.append(f.reshape(N_LEGS, 3).max(axis=0))

    def result(self, m, d):
        t = np.array(self.taus)
        return {"peak": float(t.max()), "p95": float(np.percentile(t, 95)),
                "sat": float(np.mean(t >= 0.999 * self.limit)), "by_joint": np.array(self.by_joint).max(axis=0)}


class Tilt:
    def __init__(self):
        self.tilts = []

    def sample(self, m, d, step):
        if step % LOG_EVERY == 0:
            self.tilts.append(tilt_deg(d))

    def result(self, m, d):
        return {"tilt": max(self.tilts)}


class Margin:
    """Static stability margin from the feet actually touching (foot touch sensors)."""
    def __init__(self):
        self.margins, self.touch, self.sites, self.hub = [], None, None, None

    def sample(self, m, d, step):
        if self.touch is None:
            self.touch = [m.sensor(f"foot{i}_touch").adr[0] for i in range(N_LEGS)]
            self.sites = [m.site(f"foot{i}").id for i in range(N_LEGS)]
            self.hub = m.body("hub").id
        if step % LOG_EVERY == 0:
            planted = d.sensordata[self.touch] > 1e-3
            self.margins.append(margin(d.site_xpos[self.sites][planted, :2], d.subtree_com[self.hub][:2]))

    def result(self, m, d):
        mg = np.array(self.margins)
        mg[~np.isfinite(mg)] = -0.1        # fewer than three feet down
        return {"margin_p5": float(np.percentile(mg, 5))}


def standard_probes(torque_limit: float) -> list:
    """The gait-table measures: speed, torque, tilt, contact margin."""
    return [Progress(), Torque(torque_limit), Tilt(), Margin()]


# ---------------------------------------------------------------- the loop
def rollout(m: mujoco.MjModel, policy: Policy, t_end: float, *, settle: float = SETTLE,
            t_meas: float = 0.0, probes=(), d: mujoco.MjData | None = None, reset: bool = True,
            ctrl_hz: float = CTRL_HZ, fall_z: float | None = FALL_Z,
            until: Callable[[mujoco.MjData], bool] | None = None,
            on_step: Callable[[mujoco.MjData], None] | None = None) -> dict:
    """Step from the standing keyframe (or from `d` as is, reset=False) to absolute time t_end.

    Returns the probes' metrics plus fell (hub below fall_z), stopped (`until` returned True,
    checked at control ticks), t (sim time reached) and x, y (final hub position). On a fall the probes are not read.
    """
    if d is None:
        d = mujoco.MjData(m)
    if reset:
        mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
        # derived quantities (body and camera poses, sensors) for a policy called before
        # the first step (settle=0): without this the first camera frame is rendered from
        # the origin and the first sensor read is zeros. Physics is unchanged (bit-identical).
        mujoco.mj_forward(m, d)
    every = int(round(1 / (ctrl_hz * m.opt.timestep)))
    io = ServoIO(m, d)                     # bus rate, delay, backlash when the scene has them
    step, stopped = 0, False
    while d.time < t_end:
        if step % every == 0:
            if until is not None and until(d):
                stopped = True
                break
            if d.time >= settle:
                io.command(policy(d.time - settle, d))
        io.step()
        step += 1
        if on_step is not None:
            on_step(d)
        if fall_z is not None and d.qpos[2] < fall_z:
            return {"fell": True, "stopped": False, "t": d.time, "x": d.qpos[0], "y": d.qpos[1]}
        if d.time >= t_meas:
            for p in probes:
                p.sample(m, d, step)
    out = {"fell": False, "stopped": stopped, "t": d.time, "x": d.qpos[0], "y": d.qpos[1]}
    for p in probes:
        out.update(p.result(m, d))
    return out


# ---------------------------------------------------------------- policy adapters
def teleop_policy(ctl, command: Callable[[float], tuple] | tuple) -> Policy:
    """hexapod.teleop.TeleopController driven by a fixed or time-varying (vx, vy, wz)."""
    dt = 1 / CTRL_HZ
    cmd = command if callable(command) else (lambda t: command)
    return lambda t, d: ctl.step(dt, cmd(t))


def gait_policy(gait, vx: float, vy: float = 0.0, wz: float = 0.0) -> Policy:
    """hexapod.gait.Gait open loop."""
    return lambda t, d: gait.joints(t, vx, vy, wz)
