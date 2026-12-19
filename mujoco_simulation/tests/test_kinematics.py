"""IK/FK in hexapod/kinematics.py must agree with the generated MuJoCo model."""
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.kinematics import Geometry, body_ik, leg_fk, leg_ik, leg_to_body  # noqa: E402

G = Geometry.load()


@pytest.fixture(scope="module")
def model():
    return mujoco.MjModel.from_xml_path(str(ROOT / "model" / "hexapod.xml"))


def test_ik_inverts_fk():
    rng = np.random.default_rng(0)
    for _ in range(500):
        # servo-centred angles; knee kept on the knee-up branch (planar knee angle in (-pi, 0))
        q = np.array([rng.uniform(-1, 1), rng.uniform(-1.2, 1.2), rng.uniform(-1.5, 1.2)])
        radial = leg_fk(G, np.array([0.0, q[1], q[2]]))[0]
        if radial < 0.02:   # foot at or behind the coxa yaw axis: not a usable pose, yaw flips
            continue
        assert np.allclose(leg_ik(G, leg_fk(G, q)), q, atol=1e-9)


def test_fk_matches_mujoco(model):
    """Random joint angles, hub at the origin: foot sites must match our FK."""
    d = mujoco.MjData(model)
    rng = np.random.default_rng(1)
    for _ in range(50):
        q = rng.uniform(-1.0, 1.0, size=(G.n_legs, 3))
        d.qpos[:] = 0
        d.qpos[3] = 1.0          # identity quaternion, hub at origin
        d.qpos[7:] = q.ravel()
        mujoco.mj_kinematics(model, d)
        for i in range(G.n_legs):
            ours = leg_to_body(G, i, leg_fk(G, q[i]))
            assert np.allclose(d.site(f"foot{i}").xpos, ours, atol=1e-6), f"leg {i}"


def test_stand_keyframe_feet_on_floor(model):
    d = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, d, model.key("stand").id)
    mujoco.mj_kinematics(model, d)
    z = [d.site(f"foot{i}").xpos[2] for i in range(G.n_legs)]
    assert np.allclose(z, 0, atol=1e-6)


def test_home_pose_matches_cad():
    """Servos centred: foot tips where the builder's CAD puts them (docs/dimensions.md)."""
    from hexapod.kinematics import leg_to_body as l2b
    tips = np.array([l2b(G, i, leg_fk(G, np.zeros(3))) for i in range(G.n_legs)]) * 1000
    assert np.allclose(np.abs(tips[[0, 1, 3, 4]]), [205.205, 155.205, 131.734], atol=0.01)
    assert np.allclose(np.abs(tips[[2, 5]]), [0, 196.534, 131.734], atol=0.01)


def test_body_ik_out_of_reach():
    with pytest.raises(ValueError):
        body_ik(G, np.full((6, 3), 5.0))
