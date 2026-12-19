"""Servo interface between a controller's joint targets and MuJoCo's position actuators.

The plain model applies each 100 Hz target at the next 2 ms physics step. The real chain
is slower and looser: the firmware writes goal positions on the DYNAMIXEL bus at 50 Hz
(dxlTask, period_ms::kDxl = 20), the servo acts on a goal some ms later, and the gear train
has play. Nominal values are in params.yaml servo (bus_hz 50, delay and backlash 0 until
measured), written into the model by model/build_mjcf.py as the custom numeric
"servo_io" = [bus_hz, delay_s, backlash_rad, profile_velocity, profile_accel];
Scene fields override them (sim/scene.py). Every
loop that steps a model gets them without extra arguments:

    io = ServoIO(m, d)        # after the reset
    io.command(target)        # at each control tick, instead of d.ctrl[:] = target
    io.step()                 # instead of mujoco.mj_step(m, d)

  bus_hz    the latest target is sampled onto the bus at these instants (t = k / bus_hz);
            targets in between never reach the servos
  delay     each goal acts this long after it was sampled
  backlash  total gear play: the servo pushes only once the goal is more than half of it
            away from the output (the encoder is on the output shaft), i.e. a dead band of
            +-backlash/2 on the position error. The joint sags by up to that much under load.
  profile   the servo's own motion profile (DYNAMIXEL protocol 2.0 Profile Velocity /
            Profile Acceleration, registers 112 / 108; 0 = off, the servo jumps to each goal):
            the servo's internal goal moves toward the bus goal at most profile_velocity
            rad/s, changing speed at most profile_accel rad/s^2 (0: no acceleration limit),
            and stops on the goal. Without it a 50 Hz bus hands the servos 20 ms steps and
            the swing peaks rise ~15% (the builder's firmware never sets the profile).

With bus_hz 0 and no delay or backlash (or no "servo_io" in the model) ServoIO writes
d.ctrl and steps: bit-identical to the plain loop.
"""
from __future__ import annotations

from collections import deque

import mujoco
import numpy as np

NUMERIC = "servo_io"


def servo_settings(m: mujoco.MjModel) -> tuple[float, ...]:
    """(bus_hz or 0, delay s, backlash rad, profile velocity rad/s, profile accel rad/s^2)
    stored in the model; zeros when absent."""
    try:
        data = [float(x) for x in m.numeric(NUMERIC).data]
    except KeyError:
        data = []
    return tuple(data + [0.0] * (5 - len(data)))[:5]


class ServoIO:
    def __init__(self, m: mujoco.MjModel, d: mujoco.MjData):
        self.m, self.d = m, d
        self.bus, self.delay, backlash, self.pv, self.pa = servo_settings(m)
        self.half = 0.5 * backlash
        self.plain = self.bus == 0 and self.delay == 0 and self.half == 0 and self.pv == 0
        self.dt = m.opt.timestep
        self.p = d.ctrl.copy()                  # the servo's profiled internal goal
        self.v = np.zeros_like(self.p)
        self.target = d.ctrl.copy()             # latest from the controller
        self.goal = d.ctrl.copy()               # what the servos act on
        self.queue: deque = deque()
        self.next_bus = d.time
        self.qadr = m.jnt_qposadr[m.actuator_trnid[:, 0]]

    def set_profile(self, velocity: float | None = None, accel: float | None = None) -> None:
        """Change the motion profile mid-run (rad/s, rad/s^2; 0 = off), as writing the
        servos' profile registers does. The profiled goal restarts from the current one."""
        if velocity is not None:
            self.pv = velocity
        if accel is not None:
            self.pa = accel
        self.plain = self.bus == 0 and self.delay == 0 and self.half == 0 and self.pv == 0
        self.p, self.v = self.d.ctrl.copy(), np.zeros_like(self.v)

    def command(self, target) -> None:
        target = np.asarray(target, float).ravel()
        if self.plain:
            self.d.ctrl[:] = target
            return
        self.target = target.copy()
        if self.bus == 0:
            self.queue.append((self.d.time + self.delay, self.target))

    def step(self) -> None:
        d = self.d
        if not self.plain:
            t = d.time + 1e-9
            if self.bus and t >= self.next_bus:
                self.queue.append((self.next_bus + self.delay, self.target))
                self.next_bus += 1.0 / self.bus
            while self.queue and self.queue[0][0] <= t:
                self.goal = self.queue.popleft()[1]
            goal = self._profile() if self.pv else self.goal
            if self.half:
                q = d.qpos[self.qadr]
                e = goal - q
                d.ctrl[:] = q + np.sign(e) * np.maximum(np.abs(e) - self.half, 0.0)
            else:
                d.ctrl[:] = goal
        mujoco.mj_step(self.m, d)

    def _profile(self) -> np.ndarray:
        e, dt = self.goal - self.p, self.dt
        if self.pa:
            # fastest speed that can still stop on the goal, capped at the profile velocity
            v_des = np.sign(e) * np.minimum(self.pv, np.sqrt(2.0 * self.pa * np.abs(e)))
            self.v += np.clip(v_des - self.v, -self.pa * dt, self.pa * dt)
            step = self.v * dt
            over = np.abs(step) >= np.abs(e)                 # arrives this step: stop on the goal
            self.p = np.where(over, self.goal, self.p + step)
            self.v[over] = 0.0
        else:
            self.p = self.p + np.clip(e, -self.pv * dt, self.pv * dt)
        return self.p
