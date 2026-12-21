"""Vitor's full firmware controller (ControllerCore) in the MuJoCo loop: it builds from his
source policy, arms through his safety state machine, walks the model, and stops on the
kill switch and on a stale Jetson command."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from sim.firmware_core import FW_ROOT, FirmwareCore, sources
from sim.rollout import CTRL_HZ, rollout
from sim.scene import Scene, model

DT = round(1000 / CTRL_HZ)


def _arm(core: FirmwareCore, q=None, ticks: int = 30) -> dict:
    """Arm switch off long enough to be seen in Disarmed, then on (a rising edge)."""
    q = np.zeros(18) if q is None else q
    core.set_safety(armed=False)
    for _ in range(10):
        core.step(DT, q)
    core.set_safety(armed=True, autonomy=True)
    info = {}
    for _ in range(ticks):
        core.set_motion("tripod")
        _, _, _, info = core.step(DT, q)
    return info


def test_sources_follow_the_firmware_cmake_policy():
    names = {p.relative_to(FW_ROOT / "src").as_posix() for p in sources()}
    for embedded in ("main.cpp", "app/tasks.cpp", "board/board.cpp", "dxl/dxl_bus.cpp"):
        assert embedded not in names
    for portable in ("controller/controller_core.cpp", "gait/gait_engine.cpp",
                     "safety/state_machine.cpp"):
        assert portable in names


def test_arming_reaches_jetson_assisted_with_the_gate_open():
    core = FirmwareCore()
    core.set_safety(armed=False)
    _, _, _, info = core.step(DT, np.zeros(18))
    _, _, _, info = core.step(DT, np.zeros(18))
    assert info["state"] == "Disarmed" and not info["motion_gate"]
    info = _arm(core)
    assert info["state"] == "JetsonAssisted" and info["motion_gate"] and info["complete"]


def test_arm_switch_already_on_at_power_up_does_not_arm():
    core = FirmwareCore()
    core.set_safety(armed=True, autonomy=True)
    for _ in range(100):
        core.set_motion("tripod", vx=0.5)
        send, _, _, info = core.step(DT, np.zeros(18))
        assert not send
    assert info["state"] == "Disarmed"


def test_kill_switch_closes_the_gate():
    core = FirmwareCore()
    _arm(core)
    core.set_safety(kill=True, armed=True, autonomy=True)
    send, _, _, info = core.step(DT, np.zeros(18))
    assert not send and not info["motion_gate"]
    assert info["state"] in ("Estop", "Disarmed", "FaultSoft")


def test_stale_jetson_command_stops_the_robot():
    """SET_MOTION expires after its validity: the controller drops out of JetsonAssisted
    (to RC manual, sticks centred) and the model stops instead of walking on."""
    core = FirmwareCore()
    last = [np.zeros(18)]
    track, states = [], []

    def policy(t, d):
        track.append((t, d.qpos[0]))
        core.set_safety(armed=t > 0.3, autonomy=t > 0.3)
        if 1.0 < t < 3.0:                                # Jetson link drops at 3 s
            core.set_motion("tripod", vx=0.5, validity_ms=200)
        send, g, _, info = core.step(DT, d.qpos[7:25])
        states.append((t, info["state"]))
        if send:
            last[0] = g
        return last[0]

    rollout(model(Scene()), policy, 6.0, settle=0.0, fall_z=None)
    left = min(t for t, s in states if t > 3.0 and s != "JetsonAssisted")
    assert left < 3.6
    tr = np.array(track)
    x = lambda a: np.interp(a, tr[:, 0], tr[:, 1])
    assert x(3.0) - x(2.0) > 0.08                        # walking before the drop
    assert x(4.0) - x(3.0) < 0.05                        # short coast
    assert abs(x(6.0) - x(4.5)) < 0.005                  # then standing


def test_full_controller_walks_the_model_forward():
    core = FirmwareCore()
    last = [np.zeros(18)]
    track = []

    def policy(t, d):
        track.append(d.qpos[:2].copy())
        core.set_safety(armed=t > 0.3, autonomy=t > 0.3)    # off at power-up, then on
        if t > 1.0:
            core.set_motion("tripod", vx=0.5)
        send, g, _, _ = core.step(DT, d.qpos[7:25])
        if send:
            last[0] = g
        return last[0]

    T = 5.0
    rollout(model(Scene()), policy, T, settle=0.0, fall_z=None)
    tr = np.array(track)
    v = (tr[-1] - tr[len(tr) // 2]) / (T / 2)
    assert 0.08 < v[0] < 0.12 and abs(v[1]) < 0.01      # ~0.1 m/s forward, as the pipeline
