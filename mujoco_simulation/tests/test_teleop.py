"""Teleop controller: reachable targets across band changes, settles when idle, drives the sim."""
import sys
from pathlib import Path

import mujoco
import pytest
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.teleop import TeleopController  # noqa: E402

DT = 0.01


def run(ctl, seconds, target):
    for _ in range(int(round(seconds / DT))):
        ctl.step(DT, target)


def test_full_speed_ramp_and_turns_stay_reachable():
    ctl = TeleopController()
    v = ctl.lim.v_max
    for target in [(v, 0, 0), (0, v, 0), (-v, 0, 0), (0, 0, ctl.lim.wz_max), (v * 0.7, -v * 0.7, 0.5), (0, 0, 0)]:
        run(ctl, 3.0, target)
    assert ctl.ik_misses == 0


def test_settles_on_six_feet_when_idle():
    ctl = TeleopController()
    run(ctl, 2.0, (0.5 * ctl.lim.v_max, 0, 0))
    run(ctl, 3.0, (0, 0, 0))
    assert ctl.lift == 0.0
    feet = ctl.gait.feet_phase(ctl.phase, *ctl.cmd, lift=ctl.lift)
    assert np.allclose(feet[:, 2], -ctl.height, atol=1e-9)


def test_gait_speed_never_exceeds_band():
    """The speed fed to the gait stays within the validated speed of the band(s) in use,
    even while the command itself runs ahead during an upshift."""
    ctl = TeleopController()
    ran_ahead = False
    for target in [(ctl.lim.v_max, 0, 0), (0, 0, 0), (0, 0, ctl.lim.wz_max)]:
        for _ in range(300):
            ctl.step(DT, target)
            assert ctl.speed_of(ctl.gait_cmd) <= ctl.gait_cap + 1e-9
            assert ctl.gait_cap <= 1.05 * ctl.band.v + 1e-9
            ran_ahead |= ctl.speed_of(ctl.cmd) > ctl.gait_cap + 1e-6
    assert ran_ahead, "test never exercised the cap"


def test_drives_the_simulated_robot_forward():
    m = mujoco.MjModel.from_xml_path(str(ROOT / "model" / "hexapod.xml"))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    ctl = TeleopController()
    substeps = int(round(DT / m.opt.timestep))
    for _ in range(int(3.0 / DT)):
        d.ctrl[:] = ctl.step(DT, (0.1, 0, 0)).ravel()
        for _ in range(substeps):
            mujoco.mj_step(m, d)
    # 3 s at 0.1 m/s after a 0.4 s ramp is ~0.25 m; accept 70%
    assert d.qpos[0] > 0.7 * 0.25
    assert abs(d.qpos[1]) < 0.05
    assert d.qpos[2] > 0.75 * ctl.params["stance"]["body_height"]


def test_keyboard_arrows_set_direction_of_travel():
    from sim.teleop import (K_DOWN, K_END, K_LEFT, K_UP, KP, SPEED_STEP, TURN_STEP, Command)
    c = Command(v_max=0.4, wz_max=0.8)
    c.on_key(K_UP); c.on_key(K_UP)                       # forward, twice as fast
    assert np.allclose(c.target(), (2 * SPEED_STEP, 0, 0))
    c.on_key(K_LEFT)                                     # same speed, now to the left
    assert np.allclose(c.target(), (0, 2 * SPEED_STEP, 0))
    c.on_key(K_UP); c.on_key(K_DOWN)                     # forward, then opposite: slow down
    assert np.allclose(c.target(), (SPEED_STEP, 0, 0))
    c.on_key(KP[9])                                      # numpad 9: forward-right diagonal
    t = c.target()
    assert t[0] == pytest.approx(-t[1]) and np.hypot(t[0], t[1]) == pytest.approx(SPEED_STEP)
    c.on_key(K_END)                                      # turn right, keeps translating
    assert c.target()[2] == pytest.approx(-TURN_STEP)
    c.on_key(KP[5])                                      # stop
    assert np.allclose(c.target(), 0)
    for _ in range(50):
        c.on_key(K_UP)
    assert c.target()[0] == pytest.approx(0.4)           # capped at v_max
