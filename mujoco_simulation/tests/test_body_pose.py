"""Body pose input and joint limits: feet stay planted while the hub tilts and shifts;
limits clamp or raise as config/control.yaml says."""
import sys
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.config import load_control  # noqa: E402
from hexapod.kinematics import (BodyPose, Geometry, JointLimitError, neutral_to_body,  # noqa: E402
                                solve_ik, stance_feet)
from hexapod.teleop import TeleopController  # noqa: E402

G = Geometry.load()
C = load_control()
P = __import__("yaml").safe_load((ROOT / "model" / "params.yaml").read_text())
FEET = stance_feet(G, P["stance"]["foot_reach"], P["stance"]["body_height"])


def test_rotation_matches_quaternion():
    pose = BodyPose(roll=0.1, pitch=-0.15, yaw=0.2)
    r = np.zeros(9)
    mujoco.mju_quat2Mat(r, pose.quat())
    assert np.allclose(r.reshape(3, 3), pose.rotation(), atol=1e-12)


def test_feet_stay_planted_in_mujoco():
    """Place the hub at the pose and the joints at solve_ik: foot sites land on the targets."""
    m = mujoco.MjModel.from_xml_path(str(ROOT / "model" / "hexapod.xml"))
    d = mujoco.MjData(m)
    h = P["stance"]["body_height"]
    p = C.pose
    for pose in [BodyPose(roll=p.max_roll), BodyPose(pitch=-p.max_pitch), BodyPose(yaw=p.max_yaw),
                 BodyPose(x=p.max_shift / 2, y=-p.max_shift / 2, z=0.01, roll=-p.max_roll / 2, pitch=p.max_pitch / 2)]:
        res = solve_ik(G, FEET, pose, mode="raise", margin=C.ik.limit_margin)
        d.qpos[:3] = [pose.x, pose.y, h + pose.z]
        d.qpos[3:7] = pose.quat()
        d.qpos[7:] = res.q.ravel()
        mujoco.mj_kinematics(m, d)
        world = FEET + [0, 0, h]
        for i in range(G.n_legs):
            assert np.allclose(d.site(f"foot{i}").xpos, world[i], atol=1e-6), (pose, i)


def test_zero_pose_is_plain_body_ik():
    assert np.allclose(neutral_to_body(BodyPose(), FEET), FEET)


def test_limits_clamp_or_raise():
    """Tighten the knee limit past the stance angle: clamp clips it, raise refuses."""
    knee = solve_ik(G, FEET).q[0, 2]                     # about -105 deg
    lim = G.limits.copy()
    lim[2, 0] = knee + 0.1                                # knee may not bend this far
    g = replace(G, limits=lim)
    res = solve_ik(g, FEET, mode="clamp")
    assert res.clamped[:, 2].all() and not res.clamped[:, :2].any()
    assert np.allclose(res.q[:, 2], lim[2, 0])
    with pytest.raises(JointLimitError) as e:
        solve_ik(g, FEET, mode="raise")
    assert isinstance(e.value, ValueError) and e.value.joint == 2
    assert not solve_ik(G, FEET, mode="raise").clamped.any()   # real limits: stance is fine


def test_teleop_body_pose_is_clipped_and_rate_limited():
    ctl = TeleopController()
    ctl.set_body_pose(roll=1.0, x=1.0)           # way past the limits
    ctl.step(0.01, (0, 0, 0))
    assert np.isclose(ctl.pose_now[0], C.pose.rate * 0.01)
    for _ in range(300):
        ctl.step(0.01, (0, 0, 0))
    assert np.isclose(ctl.pose_now[0], C.pose.max_roll)
    assert np.isclose(ctl.pose_now[3], C.pose.max_shift)
    assert ctl.ik_misses == 0 and ctl.limit_clamps == 0


def test_tilted_body_keeps_walking():
    """Full pose command while walking at every speed: limits shrink, no foot out of reach;
    the full pose comes back once the robot settles."""
    for vf in (0.3, 0.6, 1.0):
        for kw in (dict(pitch=-C.pose.max_pitch), dict(roll=C.pose.max_roll), dict(x=C.pose.max_shift),
                   dict(y=C.pose.max_shift, pitch=C.pose.max_pitch)):
            ctl = TeleopController()
            ctl.set_body_pose(**kw)
            for _ in range(600):
                ctl.step(0.01, (vf * ctl.lim.v_max, 0, 0))
            assert ctl.ik_misses == 0, (vf, kw)
            for _ in range(400):
                ctl.step(0.01, (0, 0, 0))
            assert np.allclose(ctl.pose_now, ctl.pose_target), (vf, kw)
