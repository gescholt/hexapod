"""Depth camera -> heightmap: flat floor reads zero, obstacles read their height, and the
camera pose in the generated model matches params.yaml."""
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.terrain import depth_to_points, heightmap  # noqa: E402
from sim.camera_feed import OBSTACLES, Camera, estimate, load_scene  # noqa: E402

PARAMS = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())


def standing(obstacles: bool):
    m = load_scene(obstacles)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    mujoco.mj_forward(m, d)
    return m, d


def test_points_from_a_synthetic_plane():
    # camera 1 m up looking straight down: every pixel at depth 1 lands on z = 0
    pts = depth_to_points(np.ones((48, 64)), 60.0, np.array([0, 0, 1.0]), np.eye(3))
    assert np.allclose(pts[:, 2], 0.0)
    half = np.tan(np.deg2rad(30))   # vertical half-extent at 1 m
    assert pts[:, 1].max() == pytest.approx(half * 47 / 48, rel=1e-6)


def test_head_camera_pose_matches_params():
    m, d = standing(False)
    cam = PARAMS["payload"]["camera"]
    pos, mat = Camera(m).pose(d)
    hub = d.xpos[m.body("hub").id]
    front = cam["size"][1] / 2 + 0.002                      # lens on the front face of the box
    pitch = np.deg2rad(cam["mount"]["pitch_down_deg"])
    assert pos[0] - hub[0] == pytest.approx(cam["mount"]["x"] + front * np.cos(pitch), abs=1e-3)
    assert pos[2] - hub[2] == pytest.approx(cam["mount"]["z"] - front * np.sin(pitch), abs=1e-3)
    look = -mat[:, 2]
    assert np.rad2deg(np.arcsin(-look[2])) == pytest.approx(cam["mount"]["pitch_down_deg"], abs=0.5)
    assert look[0] > 0.8                                     # looks forward (+x)
    assert m.cam_fovy[m.cam("head").id] == pytest.approx(cam["fovy_deg"])


def test_flat_floor_reads_zero_and_robot_is_masked():
    m, d = standing(False)
    cam = Camera(m)
    rgb, depth, mask = cam.capture(d)
    hm = estimate(cam, d, depth, mask)
    z = hm.z[hm.observed]
    assert hm.observed.mean() > 0.3
    assert np.abs(z).max() < 0.005      # includes the cells around the front feet


def test_obstacles_read_their_height():
    m, d = standing(True)
    cam = Camera(m)
    rgb, depth, mask = cam.capture(d)
    hm = estimate(cam, d, depth, mask)
    xs = hm.x0 + hm.cell * np.arange(hm.z.shape[0])
    ys = hm.y0 + hm.cell * np.arange(hm.z.shape[1])
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    for _, (x, y), half in OBSTACLES:
        # cells well inside the top face; at grazing angles some rows are unobserved (NaN)
        inside = (np.abs(X - x) < half[0] - hm.cell) & (np.abs(Y - y) < half[1] - hm.cell)
        z = hm.z[inside & hm.observed]
        assert z.size > 0.3 * inside.sum()
        assert np.median(z) == pytest.approx(2 * half[2], abs=0.005)
