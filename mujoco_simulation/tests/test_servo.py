"""Servo chain (sim/servo.py ServoIO): bus rate, delay, backlash, and the plain path."""
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from sim.scene import Scene, model  # noqa: E402
from sim.servo import ServoIO, servo_settings  # noqa: E402

J = 1          # leg 1 femur


def step_response(scene: Scene, t_step: float, t_end: float = 0.6, dq: float = 0.1):
    """Command a +dq step on one joint at t_step (100 Hz ticks); return when the actuator's
    goal first moved, and the final position error (rad)."""
    m = model(scene)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    mujoco.mj_forward(m, d)
    io, q0, n, first = ServoIO(m, d), d.ctrl.copy(), 0, None
    while d.time < t_end:
        if n % 5 == 0:
            tgt = q0.copy()
            if d.time >= t_step - 1e-9:
                tgt[J] += dq
            io.command(tgt)
        before = d.time
        io.step()
        n += 1
        if first is None and d.ctrl[J] > q0[J] + dq / 2:
            first = before
    qadr = m.jnt_qposadr[m.actuator_trnid[J, 0]]
    return first, q0[J] + dq - d.qpos[qadr]


def test_settings_travel_in_the_model():
    assert servo_settings(model(Scene())) == (50.0, 0.0, 0.0, 5.76, 60.0)   # params.yaml
    assert servo_settings(model(Scene(bus_hz=0, profile_velocity=0))) == (0.0, 0.0, 0.0, 0.0, 60.0)
    bus, delay, bl, _, _ = servo_settings(model(Scene(servo_delay=0.01, backlash_deg=1.0)))
    assert (bus, delay) == (50.0, 0.01) and np.isclose(bl, np.deg2rad(1.0))


def test_plain_path_is_immediate():
    first, _ = step_response(Scene(bus_hz=0, profile_velocity=0), 0.11)
    assert np.isclose(first, 0.11, atol=1e-6)


def test_bus_holds_until_its_next_write():
    first, _ = step_response(Scene(profile_velocity=0), 0.11)          # bus writes at 0.10, 0.12, ...
    assert np.isclose(first, 0.12, atol=1e-6)


def test_delay_adds_to_the_bus():
    first, _ = step_response(Scene(servo_delay=0.012, profile_velocity=0), 0.11)
    assert np.isclose(first, 0.132, atol=2.1e-3)              # 2 ms physics grid


def test_backlash_lets_the_joint_sag_by_half_the_play():
    _, e0 = step_response(Scene(bus_hz=0, profile_velocity=0), 0.1)
    _, e1 = step_response(Scene(bus_hz=0, profile_velocity=0, backlash_deg=1.0), 0.1)
    assert np.isclose(np.rad2deg(e1 - e0), 0.5, atol=0.1)


def test_joint_friction_and_contact_fields():
    m = model(Scene(joint_friction=0.05, foot_timeconst=0.01, timestep=0.001))
    assert np.all(m.dof_frictionloss[6:] == 0.05) and np.all(m.dof_frictionloss[:6] == 0)
    feet = [i for i in range(m.ngeom) if m.geom_bodyid[i] != 0 and m.geom_contype[i]]
    assert np.all(m.geom_solref[feet, 0] == 0.01) and np.all(m.geom_priority[feet] == 1)
    assert m.opt.timestep == 0.001


def test_profile_ramps_the_goal():
    """Servo motion profile: a 0.1 rad goal step is followed at <= profile velocity, with
    acceleration <= profile_accel, and ends on the goal."""
    from sim.servo import ServoIO
    m = model(Scene(bus_hz=0, profile_velocity=2.0, profile_accel=40.0))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    mujoco.mj_forward(m, d)
    io, q0 = ServoIO(m, d), d.ctrl.copy()
    tgt = q0.copy()
    tgt[J] += 0.1
    io.command(tgt)
    path = []
    while d.time < 0.3:
        io.step()
        path.append(d.ctrl[J])
    v = np.diff(np.r_[q0[J], path]) / m.opt.timestep
    assert v.max() <= 2.0 + 1e-9 and np.diff(v).max() <= 40.0 * m.opt.timestep + 1e-9
    assert np.isclose(path[-1], tgt[J]) and np.isclose(path[24], q0[J] + 0.05, atol=0.02)
