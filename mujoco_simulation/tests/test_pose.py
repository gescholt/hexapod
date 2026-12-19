"""Leg odometry (hexapod/pose.py) on synthetic poses, and the foothold controllers behind
the teleop interface (sim/footholds.py FootholdDriver)."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.kinematics import Geometry, body_to_leg, leg_ik, stance_feet  # noqa: E402
from hexapod.pose import LegOdometry, PoseEKF, rigid_fit, rot_zyx, support_area  # noqa: E402

import yaml  # noqa: E402

G = Geometry.load()
STANCE = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())["stance"]


def joints_for(feet_odom, R, t):
    """Joint angles that put each foot at its odom position for body pose (R, t)."""
    B = (feet_odom - t) @ R          # odom -> body (R orthonormal)
    return np.array([leg_ik(G, body_to_leg(G, i, B[i])) for i in range(6)])


def test_rigid_fit_recovers_pose():
    rng = np.random.default_rng(1)
    B = rng.normal(0, 0.2, (4, 3))
    R0, t0 = rot_zyx(0.4, 0.05, -0.03), np.array([0.3, -0.1, 0.13])
    R, t = rigid_fit(B, B @ R0.T + t0)
    assert np.allclose(R, R0, atol=1e-9) and np.allclose(t, t0, atol=1e-9)


def test_support_area():
    sq = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]], float)
    assert abs(support_area(sq[[0, 2, 1, 3]]) - 4.0) < 1e-12          # any order
    assert support_area(np.array([[0, 0], [1, 0], [2, 0]], float)) < 1e-12


def _walk(lo, tilt_fn=None, steps=12, tilt_true=(0.0, 0.0)):
    """Tripod steps forward with the body tilted by tilt_true; lo sees joint angles only."""
    h = STANCE["body_height"]
    feet = stance_feet(G, STANCE["foot_reach"], 0.0).copy()
    feet[:, 2] = 0.0
    R = rot_zyx(0.0, tilt_true[1], tilt_true[0])
    t = np.array([0.0, 0.0, h])
    groups = ({0, 2, 4}, {1, 3, 5})
    pose = lo.update(joints_for(feet, R, t), set(range(6)), np.zeros(3), h,
                     tilt_fn(R) if tilt_fn else None)
    for k in range(steps):
        swing = groups[k % 2]
        down = set(range(6)) - swing
        for s in np.linspace(0, 1, 6)[1:]:                      # body moves 2 cm over the stance
            tt = t + [0.02 * s, 0.0, 0.0]
            pose = lo.update(joints_for(feet, R, tt), down, None, None, tilt_fn(R) if tilt_fn else None)
        t = t + [0.02, 0.0, 0.0]
        for i in swing:                                         # swing feet land 4 cm ahead
            feet[i, 0] += 0.04
        pose = lo.update(joints_for(feet, R, t), set(range(6)), None, None, tilt_fn(R) if tilt_fn else None)
    return pose, t, R


def test_leg_odometry_tracks_a_walk():
    lo = LegOdometry(G)
    pose, t, R = _walk(lo)
    assert np.linalg.norm(pose.t - t) < 1e-3 and np.allclose(pose.R, R, atol=1e-3)
    assert lo.fits > 0


def test_imu_tilt_is_used():
    lo = LegOdometry(G)
    tilt = (0.03, -0.05)
    pose, t, R = _walk(lo, tilt_fn=lambda R: tilt, tilt_true=tilt)
    assert np.allclose(pose.rpy[:2], tilt, atol=1e-6)
    assert np.linalg.norm(pose.t - t) < 1e-3


def test_ekf_tracks_a_walk_with_tilt():
    ekf = PoseEKF(G, sigma_fk=0.001)
    tilt = (0.03, -0.05)
    pose, t, R = _walk(ekf, tilt_fn=lambda R: tilt, tilt_true=tilt)
    assert np.linalg.norm(pose.t - t) < 2e-3
    assert np.allclose(pose.rpy[:2], tilt, atol=2e-3) and abs(pose.rpy[2]) < 2e-3
    assert ekf.slips == 0


def test_ekf_rejects_a_slipping_foot():
    """One of six planted feet slides 3 cm: the EKF drops it (slip) and holds the pose;
    the rigid fit is pulled along."""
    h = STANCE["body_height"]
    feet = stance_feet(G, STANCE["foot_reach"], 0.0).copy()
    feet[:, 2] = 0.0
    R, t = np.eye(3), np.array([0.0, 0.0, h])
    ekf, lo = PoseEKF(G, sigma_fk=0.002), LegOdometry(G)
    for est in (ekf, lo):
        est.update(joints_for(feet, R, t), set(range(6)), np.zeros(3), h, (0.0, 0.0))
    slid = feet.copy()
    for s in np.linspace(0, 1, 4)[1:]:
        slid[0] = feet[0] + [0.03 * s, 0.0, 0.0]
        q = joints_for(slid, R, t)
        pe = ekf.update(q, set(range(6)), tilt=(0.0, 0.0))
        pl = lo.update(q, set(range(6)), tilt=(0.0, 0.0))
    assert ekf.slips >= 1
    assert np.linalg.norm(pe.t - t) < 2e-3
    assert np.linalg.norm(pl.t - t) > 3e-3            # the fit without a gate follows the slide


def test_foothold_driver_walks_and_turns():
    import mujoco
    from sim.footholds import FootholdDriver
    from sim.scene import Scene, model
    sc = Scene(world="flat")
    m = model(sc)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    drv = FootholdDriver(sc, "contact", d)
    while d.time < 6:
        d.ctrl[:] = drv.step(0.01, (1.0, 0, 0)).ravel()          # capped at the band speed
        for _ in range(5):
            mujoco.mj_step(m, d)
    assert 0.3 < d.qpos[0] < 0.7 and abs(d.qpos[1]) < 0.05
    yaw0 = 2 * np.arctan2(d.qpos[6], d.qpos[3])
    while d.time < 10:
        d.ctrl[:] = drv.step(0.01, (0, 0, 0.4)).ravel()
        for _ in range(5):
            mujoco.mj_step(m, d)
    assert 0.8 < 2 * np.arctan2(d.qpos[6], d.qpos[3]) - yaw0 < 2.0
