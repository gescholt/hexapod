"""The robot's firmware in the loop (sim/firmware.py): it builds, its gait walks the model,
and our Python re-implementations (sim/firmware_gait.py through our IK, sim/sensors.py
ContactEstimator) agree with it, so results from either describe the robot."""
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.kinematics import Geometry, solve_ik, stance_feet  # noqa: E402
from hexapod.teleop import TeleopController  # noqa: E402
from sim.firmware import LEG_SWING, Firmware, build  # noqa: E402
from sim.firmware_gait import FirmwareGait, step_period  # noqa: E402
from sim.rollout import CTRL_HZ, rollout  # noqa: E402
from sim.scene import Scene, model  # noqa: E402
from sim.sensors import (  # noqa: E402
    Contact,
    ContactEstimator,
    EstimatorParams,
    FirmwareContactEstimator,
    Sensors,
    sensed_policy,
)

P = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
G = Geometry.load()


@pytest.fixture(scope="module", autouse=True)
def library():
    return build()


def test_stand_is_the_centred_servo_pose():
    fw = Firmware()
    fw.set_gait("stand")
    q, clamped, feet, flags = fw.update(10)
    assert np.abs(np.degrees(q)).max() < 0.5          # body height 132 mm vs CAD 131.73
    assert not clamped.any() and not (flags & LEG_SWING).any()
    assert np.allclose(feet[0], [-155, -205, -132], atol=1)   # leg 1 rear-left in frame B


@pytest.mark.parametrize("twist", [(0.5, 0, 0), (0, 0.5, 0), (0, 0, 0.7), (0.5, 0.3, 0.4)])
def test_python_gait_matches_the_firmware(twist):
    """Same keyframes, same command frame: joint goals agree to the firmware's integer-mm
    body height and 4096-tick servo resolution."""
    home = stance_feet(G, P["stance"]["foot_reach"], P["stance"]["body_height"])
    fw = Firmware()
    fw.set_gait("tripod")
    fw.set_params(132, 60, 30, 159, 128)
    fw.set_twist(*twist)
    gait = FirmwareGait(home, 0.06, 0.03, step_period(128))
    worst = 0.0
    for _ in range(300):
        q, _, _, _ = fw.update(10)
        qp = np.ravel(solve_ik(G, gait.feet(0.01, twist), mode="clamp").q)
        worst = max(worst, float(np.abs(q - qp).max()))
    assert np.degrees(worst) < 0.5


def test_firmware_gait_walks_the_model_forward():
    fw = Firmware()
    fw.set_gait("tripod")
    fw.set_params(132, 60, 30, 159, 128)
    fw.set_twist(0.5, 0.0, 0.0)
    dt_ms = round(1000 / CTRL_HZ)
    track = []

    def policy(t, d):
        track.append(d.qpos[:2].copy())
        return fw.update(dt_ms)[0]

    rollout(model(Scene()), policy, 4.0, settle=0.0, fall_z=None)
    moved = track[-1] - track[len(track) // 4]
    assert moved[0] > 0.2 and abs(moved[1]) < 0.03      # forward = our +x, ~0.1 m/s


# ---------------------------------------------------------------- contact estimator
PARAMS = EstimatorParams(near=1000, touch=100, load=400, debounce=2, stale_ms=200)
SEQUENCES = {
    "spike": [(0, 500), (0, 0), (0, 0)],
    "touchdown": [(0, 0), (1500, 0), (1500, 150), (1500, 150), (1500, 500), (1500, 500)],
    "release_far": [(1500, 500)] * 3 + [(1500, 0)] * 3 + [(0, 0)] * 3,
    "baseline_drift": [(0, 30)] * 20,
}


@pytest.mark.parametrize("name", sorted(SEQUENCES))
def test_python_contact_estimator_matches_the_firmware(name):
    py = ContactEstimator(PARAMS, np.zeros(6))
    fw = FirmwareContactEstimator(PARAMS, np.zeros(6))
    for k, (prox, pres) in enumerate(SEQUENCES[name]):
        for e in (py, fw):
            e.update(0, prox, pres, 20.0 * k)
        assert py.state[0] == fw.state[0], (name, k)
        assert py.delta[0] == fw.delta[0], (name, k)
    for e in (py, fw):
        e.tick(20.0 * len(SEQUENCES[name]) + 300)
    assert py.state[0] == fw.state[0] == Contact.STALE


def test_contact_states_agree_while_walking():
    states = {}
    for est in ("python", "firmware"):
        m = model(Scene())
        sens, log, ctl = Sensors(m, seed=0, estimator=est), [], TeleopController()
        policy = sensed_policy(lambda t, o: ctl.step(0.01, (0.1 if t > 1 else 0.0, 0, 0)), sens, log)
        rollout(m, policy, 6.0, settle=0.0)
        states[est] = np.array([o.contact for o, _ in log])
    assert (states["python"] == states["firmware"]).all()
    assert (states["firmware"] == Contact.LOADED).any() and (states["firmware"] == Contact.AIR).any()
