"""The camera's self mask from joint angles (hexapod/self_mask.py), the pose history it
is used with (hexapod.pose.PoseHistory) and the mapper's frame timestamps."""
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from hexapod.kinematics import Geometry, leg_fk, leg_points  # noqa: E402
from hexapod.pose import PoseHistory, rot_zyx  # noqa: E402
from hexapod.self_mask import Hull, SelfMask  # noqa: E402


def test_leg_points_end_at_the_foot():
    g = Geometry.load()
    q = np.array([0.3, -0.4, 0.5])
    P = leg_points(g, q)
    assert np.allclose(P[3], leg_fk(g, q))
    assert np.allclose(np.linalg.norm(P[1] - P[0]), g.coxa)
    assert np.allclose(np.linalg.norm(P[2] - P[1]), g.femur)
    assert np.allclose(np.linalg.norm(P[3] - P[2]), g.tibia)


def test_hull_encloses_the_cad_meshes():
    from self_hull import enclosed
    worst = enclosed(Hull.load())
    assert max(worst.values()) <= 1e-4, worst


def test_mask_geometry():
    """A leg straight ahead of a camera is masked; one behind it is not; a camera inside
    the hull sees nothing but leg."""
    sm = SelfMask()
    q = np.zeros(18)
    c, r = sm.spheres(q)
    w, h, fovy = 64, 40, 65.0
    look_down = np.array([[1.0, 0, 0], [0, 1, 0], [0, 0, 1]])   # camera -z = body -z
    tip = c[np.argmin(c[:, 2])]
    above = sm.image(q, tip + [0, 0, 0.3], look_down, fovy, w, h)
    assert above[h // 2, w // 2] and above.mean() < 0.5
    away = sm.image(q, tip + [0, 0, -0.3], look_down, fovy, w, h)   # legs behind the camera
    assert not away.any()
    inside = sm.image(q, c[len(c) // 2], look_down, fovy, w, h)
    assert inside.all()


def test_pose_history_interpolates():
    H = PoseHistory(keep=1.0)
    H.add(0.0, rot_zyx(0.0, 0, 0), [0, 0, 0], "a")
    H.add(0.1, rot_zyx(0.2, 0, 0), [0.01, 0, 0], "b")
    R, p, pay = H.at(0.05)
    assert np.allclose(p, [0.005, 0, 0]) and pay == "a"
    assert np.isclose(np.arctan2(R[1, 0], R[0, 0]), 0.1)
    assert H.at(-1)[2] == "a" and H.at(5)[2] == "b"                    # clamps
    for k in range(30):
        H.add(0.2 + 0.1 * k, np.eye(3), [0, 0, 0], k)
    assert H.t[-1] - H.t[0] <= 1.0                                     # forgets


SIM_CHECK = """
import numpy as np, mujoco, cv2
from sim.footholds import CameraMapper
from sim.scene import Scene, model
from hexapod.self_mask import SelfMask
m = model(Scene())
d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
rng = np.random.default_rng(0)
# 1. joint-angle mask vs MuJoCo's segmentation, standing and with the front legs raised
mp = CameraMapper(m, noise=False, latency=0.0, mask_margin=0.005)
recall, area = [], []
for k in range(6):
    if k:
        d.qpos[7:] = m.key("stand").qpos[7:] + rng.uniform(-0.5, 0.5, 18)
    mujoco.mj_forward(m, d)
    _, depth, seg = mp.cam.capture(d, rgb=False)
    robot = ~seg
    fk = ~mp._keep(depth, None, d.qpos[7:])
    if robot.sum():
        recall.append((robot & fk).sum() / robot.sum())
        area.append(fk.sum() / robot.sum())
print("MASK", min(recall), max(area))
# 2. frame timestamps: the hub slides forward; a frame taken at t=0 arrives at 0.1
for stamped in (True, False):
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    mp = CameraMapper(m, noise=False, latency=0.1, stamped=stamped)
    got = []
    for k in range(12):
        t = 0.01 * k
        d.qpos[0] = 0.5 * t
        mujoco.mj_forward(m, d)
        if mp.update(t, d):
            got.append((t, mp.last["t"], mp.last["pos"][0] - mp.mount()[0][0]))
    print("STAMP", int(stamped), *got[0])
"""


def test_sim_mask_and_frame_timestamps():
    """On the sim head camera: the joint-angle mask covers every leg pixel the segmentation
    render finds, at most ~3x their area; a frame enters the map only after its latency,
    and with the pose from when it was taken (or from arrival, stamped=False). Own process:
    EGL in the pytest process deadlocks later forked pools (sim/runner.py)."""
    env = {**os.environ, "MUJOCO_GL": os.environ.get("MUJOCO_GL", "egl"), "PYTHONPATH": str(ROOT)}
    out = subprocess.run([sys.executable, "-c", SIM_CHECK], capture_output=True, text=True, env=env,
                         cwd=ROOT, timeout=180)
    assert out.returncode == 0, out.stderr[-2000:]
    lines = {ln.split()[0] + (ln.split()[1] if ln.startswith("STAMP") else ""): ln.split()[1:]
             for ln in out.stdout.splitlines() if ln.startswith(("MASK", "STAMP"))}
    recall, area = map(float, lines["MASK"])
    assert recall > 0.999 and area < 3.0
    t, ts, x = map(float, lines["STAMP1"][1:])
    assert np.isclose(t, 0.1) and np.isclose(ts, 0.0) and abs(x) < 1e-6        # pose at capture
    t, ts, x = map(float, lines["STAMP0"][1:])
    assert np.isclose(t, 0.1) and np.isclose(ts, 0.1) and np.isclose(x, 0.05)  # pose at arrival
