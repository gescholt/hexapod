"""Camera mount calibration from the floor and the feet (hexapod/calib.py): synthetic
points (no simulation), then once on the sim camera with an injected mount error."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.calib import calibrate_mount, fit_plane, min_rotation  # noqa: E402


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def test_fit_plane_ignores_clutter():
    rng = np.random.default_rng(0)
    floor = np.c_[rng.uniform(-0.5, 0.5, (5000, 2)), rng.normal(-0.13, 0.001, 5000)]
    box = np.c_[rng.uniform(0.1, 0.2, (1500, 2)), rng.uniform(-0.1, -0.05, 1500)]
    n, d, inl = fit_plane(np.vstack([floor, box]))
    assert abs(n[2] - 1) < 1e-4 and abs(d + 0.13) < 5e-4       # origin above: n up, d < 0
    assert inl[:5000].mean() > 0.95 and inl[5000:].mean() < 0.05


def test_min_rotation():
    a, b = np.array([0, 0, 1.0]), np.array([0, np.sin(0.1), np.cos(0.1)])
    R = min_rotation(a, b)
    assert np.allclose(R @ a, b) and np.allclose(R @ R.T, np.eye(3))


def test_calibrate_recovers_pitch_and_height():
    """Camera 0.15 m above the floor looking down 30 deg; the robot believes it is 3 deg
    shallower and 5 mm higher. The fix maps the floor seen onto the plane of the feet."""
    h_body = 0.13
    feet = np.array([[0.15 * np.cos(a), 0.15 * np.sin(a), -h_body] for a in np.arange(6) * np.pi / 3])
    true_pos, true_mat = np.array([0.08, 0.0, 0.02]), rot_x(np.deg2rad(60))   # MuJoCo camera: looks along -z
    rng = np.random.default_rng(1)
    world = np.c_[rng.uniform(0.25, 0.7, 4000), rng.uniform(-0.2, 0.2, 4000), np.full(4000, -h_body)]
    pc = (world - true_pos) @ true_mat                                  # points in the camera frame
    bel_mat = true_mat @ rot_x(np.deg2rad(3))
    bel_pos = true_pos + np.array([0, 0, 0.005])
    fix = calibrate_mount(pc, feet, bel_pos, bel_mat, min_inliers=100)
    assert abs(fix.angle_deg - 3) < 0.01
    fixed = (bel_pos + fix.dpos) + pc @ (bel_mat @ fix.C).T
    assert np.abs(fixed[:, 2] + h_body).max() < 1e-6                     # floor back on the feet plane
    raw = bel_pos + pc @ bel_mat.T
    assert np.abs(raw[:, 2] + h_body).max() > 0.01                       # and it was well off before


SIM_CHECK = """
import numpy as np, mujoco
from hexapod.kinematics import leg_fk, leg_to_body
from hexapod.step_executor import StepExecutor
from sim.footholds import CameraMapper
from sim.scene import Scene, model
m = model(Scene())
d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
mujoco.mj_forward(m, d)
g = StepExecutor(speed=0.1).g
q = d.qpos[7:].reshape(6, 3)
feet = np.array([leg_to_body(g, i, leg_fk(g, q[i])) for i in range(6)])
mp = CameraMapper(m, pitch_error_deg=4.0, roll_error_deg=1.5, mount_offset=(0, 0, 0.006), latency=0.0)
fix = mp.calibrate(d, feet)
mp.update(0.0, d)
zs = [mp.map(x, y) for x in (0.3, 0.45, 0.6) for y in (-0.05, 0.0, 0.05)]
print(fix.angle_deg, np.nanmax(np.abs(zs)))
"""


def test_sim_camera_calibration():
    """On the sim head camera: 4 deg pitch, 1.5 deg roll, 6 mm height error in the believed
    mount; after calibration flat floor reads flat. Runs in its own process: an EGL renderer
    opened in the pytest process deadlocks the workers later tests fork (sim/runner.py)."""
    import os
    import subprocess
    env = {**os.environ, "MUJOCO_GL": os.environ.get("MUJOCO_GL", "egl"), "PYTHONPATH": str(ROOT)}
    out = subprocess.run([sys.executable, "-c", SIM_CHECK], capture_output=True, text=True, env=env,
                         cwd=ROOT, timeout=120)
    assert out.returncode == 0, out.stderr[-2000:]
    angle, worst = map(float, out.stdout.split()[-2:])
    assert abs(angle - np.hypot(4.0, 1.5)) < 0.3
    assert worst < 0.002                                                 # flat floor reads flat
