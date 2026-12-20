"""What the onboard depth camera sees: RGB, depth and the heightmap built from it.

    uv run python sim/camera_feed.py                 # flat floor, standing
    uv run python sim/camera_feed.py --obstacles     # box and step ahead
    uv run python sim/camera_feed.py --obstacles --vx 0.1 --seconds 3   # capture after walking
    uv run python sim/camera_feed.py --world stairs  # any world from sim/worlds.py

Writes runs/camera_feed.png (RGB | depth | heightmap). The camera is `head` in the model
(payload.camera in params.yaml: a Jetson-class robot with a D435-class depth camera,
both assumptions). The robot's own legs are masked out from its joint angles
(hexapod.self_mask) in the mapper; `Camera.capture` can also give MuJoCo's segmentation
mask (the exact one, for checks).
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from hexapod.teleop import TeleopController  # noqa: E402
from hexapod.terrain import Heightmap, depth_to_points, heightmap, to_level_frame  # noqa: E402
from sim.rollout import rollout, teleop_policy  # noqa: E402
from sim.worlds import OBSTACLES, WORLDS, build  # noqa: E402,F401

MODEL = ROOT / "model" / "hexapod.xml"
MAP_X, MAP_Y, CELL = (0.0, 2.0), (-0.8, 0.8), 0.02


def load_scene(obstacles: bool = False, world: str | None = None, seed: int = 0) -> mujoco.MjModel:
    """The robot model plus a world from sim/worlds.py (`obstacles=True` is the "obstacles"
    world: a box and a step ahead). hexapod.xml is not changed."""
    return build(world or ("obstacles" if obstacles else "flat"), seed, MODEL)[0]


class Camera:
    def __init__(self, m: mujoco.MjModel, name: str = "head", scale: float = 1.0):
        """scale: render at this fraction of the camera's resolution (same field of view)."""
        self.m, self.name = m, name
        cid = m.cam(name).id
        w, h = (np.round(m.cam_resolution[cid] * scale)).astype(int)
        self.fovy = float(m.cam_fovy[cid])
        self.r = mujoco.Renderer(m, int(h), int(w))
        self.cid = cid

    def capture(self, d: mujoco.MjData, rgb: bool = True, robot_mask: bool = True
                ) -> tuple[np.ndarray | None, np.ndarray, np.ndarray | None]:
        """RGB (H, W, 3; None with rgb=False), metric depth (H, W), and a mask that is False
        on the robot, from the segmentation render (None with robot_mask=False: the robot
        builds it from its joint angles, hexapod.self_mask)."""
        r = self.r
        if rgb:
            r.update_scene(d, camera=self.name)
            rgb = r.render().copy()
        else:
            rgb = None
        r.enable_depth_rendering()
        r.update_scene(d, camera=self.name)
        depth = r.render().copy()
        r.disable_depth_rendering()
        if not robot_mask:
            return rgb, depth, None
        r.enable_segmentation_rendering()
        r.update_scene(d, camera=self.name)
        seg = r.render().copy()
        r.disable_segmentation_rendering()
        oid, otype = np.clip(seg[..., 0], 0, None), seg[..., 1]
        # anything attached to a robot body: geoms, and sites (the foot touch spheres are drawn)
        robot = ((otype == mujoco.mjtObj.mjOBJ_GEOM) & (self.m.geom_bodyid[np.minimum(oid, self.m.ngeom - 1)] != 0)) \
            | ((otype == mujoco.mjtObj.mjOBJ_SITE) & (self.m.site_bodyid[np.minimum(oid, self.m.nsite - 1)] != 0))
        # grow the mask: silhouette-edge pixels mix robot depth with floor labels
        import cv2
        k = max(3, int(round(7 * self.r.width / self.m.cam_resolution[self.cid][0])) | 1)
        robot = cv2.dilate(robot.astype(np.uint8), np.ones((k, k), np.uint8)) > 0
        return rgb, depth, ~robot

    def pose(self, d: mujoco.MjData) -> tuple[np.ndarray, np.ndarray]:
        return d.cam_xpos[self.cid].copy(), d.cam_xmat[self.cid].reshape(3, 3).copy()


def estimate(cam: Camera, d: mujoco.MjData, depth: np.ndarray, mask: np.ndarray) -> Heightmap:
    """Depth -> level-frame heightmap around the robot's current pose."""
    pos, mat = cam.pose(d)
    pts = depth_to_points(depth, cam.fovy, pos, mat, mask)
    yaw = 2 * np.arctan2(d.qpos[6], d.qpos[3])     # hub quaternion, yaw part (small roll/pitch)
    return heightmap(to_level_frame(pts, d.qpos[:2], yaw), MAP_X, MAP_Y, CELL)


LEG_RGB = [(230, 60, 60), (240, 160, 40), (230, 230, 60), (60, 200, 90), (60, 160, 240), (190, 90, 230)]
PERCEIVE_TOP = 0.06      # m: height colour scale for steppable ground


def pixel_points(depth: np.ndarray, fovy_deg: float, pos: np.ndarray, mat: np.ndarray) -> np.ndarray:
    """(H, W) metric depth -> (H, W, 3) points in the frame of (pos, mat); NaN where no depth."""
    h, w = depth.shape
    f = (h / 2) / np.tan(np.deg2rad(fovy_deg) / 2)
    uu, vv = np.meshgrid(np.arange(w) + 0.5 - w / 2, np.arange(h) + 0.5 - h / 2)
    pc = np.stack([uu / f * depth, -vv / f * depth, -depth], axis=-1)
    p = pos + pc @ np.asarray(mat).reshape(3, 3).T
    p[depth <= 0] = np.nan
    return p


def project(p_world: np.ndarray, pos: np.ndarray, mat: np.ndarray, fovy_deg: float, w: int, h: int):
    """World point -> (u, v) pixel in a (w, h) image of the camera at (pos, mat); None if behind."""
    pc = np.asarray(mat).reshape(3, 3).T @ (np.asarray(p_world) - pos)
    if pc[2] > -0.02:
        return None
    f = (h / 2) / np.tan(np.deg2rad(fovy_deg) / 2)
    return (w / 2 + f * pc[0] / -pc[2], h / 2 - f * pc[1] / -pc[2])


def perception_overlay(rgb: np.ndarray, frame: dict, fovy: float, tmap, foot_margin: float, max_edge: float,
                       cam_true: tuple[np.ndarray, np.ndarray] | None = None, targets=(), steps=(),
                       max_range: float = 1.5) -> np.ndarray:
    """The camera picture with what the robot makes of each pixel of its latest depth frame
    (`frame` from CameraMapper.last): ground it could step on (green to yellow by height, 0
    to PERCEIVE_TOP), edges (red: a measured step, not steppable), its own legs (grey), no
    depth / out of range (dark); untinted = seen, but not enough around it to judge yet. The flat test is the planner's (TerrainMap.flat_grid). Then the planner's
    footholds: `steps` (leg, xyz) as rings, `targets` (xyz, planned, leg) of swinging legs
    as filled dots, projected with `cam_true` (the true camera pose; the footholds are in
    the planner's frame, so pose-estimate drift shows as an offset)."""
    import cv2
    H, W = rgb.shape[:2]
    depth, mask = frame["depth"], frame["mask"]
    P = pixel_points(np.where(depth < max_range, depth, 0.0), fovy, frame["pos"], frame["mat"])
    valid = np.isfinite(P[..., 0])
    i, j = tmap._index(np.nan_to_num(P[..., 0]), np.nan_to_num(P[..., 1]))
    i0, i1 = int(i[valid].min()) if valid.any() else 0, int(i[valid].max()) + 1 if valid.any() else 1
    j0, j1 = int(j[valid].min()) if valid.any() else 0, int(j[valid].max()) + 1 if valid.any() else 1
    known, flat, edges = tmap.flat_grid(i0, i1, j0, j1, foot_margin, max_edge)
    ii, jj = np.clip(i - i0, 0, i1 - i0 - 1), np.clip(j - j0, 0, j1 - j0 - 1)
    fl, ed = flat[ii, jj] & valid & mask, edges[ii, jj] & valid & mask
    zc = np.clip(np.nan_to_num(P[..., 2]) / PERCEIVE_TOP, 0, 1)
    hcol = cv2.applyColorMap((255 * zc).astype(np.uint8), cv2.COLORMAP_SUMMER)[..., ::-1]
    layer = np.zeros(depth.shape + (3,), np.uint8)
    alpha = np.zeros(depth.shape, np.float32)
    layer[fl], alpha[fl] = hcol[fl], 0.55
    layer[ed], alpha[ed] = (235, 40, 40), 0.65
    robot = ~mask
    layer[robot], alpha[robot] = (110, 110, 110), 0.7
    none = ~valid & mask
    layer[none], alpha[none] = (0, 0, 0), 0.5
    layer = cv2.resize(layer, (W, H), interpolation=cv2.INTER_NEAREST)
    alpha = cv2.resize(alpha, (W, H), interpolation=cv2.INTER_NEAREST)[..., None]
    out = (rgb * (1 - alpha) + layer * alpha).astype(np.uint8)
    if cam_true is not None:
        pos, mat = cam_true
        for leg, p in steps:
            uv = project(p, pos, mat, fovy, W, H)
            if uv is not None:
                c = (int(uv[0]), int(uv[1]))
                cv2.circle(out, c, max(4, W // 60), LEG_RGB[leg], 2, cv2.LINE_AA)
                cv2.putText(out, str(leg + 1), (c[0] + 6, c[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            LEG_RGB[leg], 1, cv2.LINE_AA)
        for p, planned, leg in targets:
            uv = project(p, pos, mat, fovy, W, H)
            if uv is not None:
                cv2.circle(out, (int(uv[0]), int(uv[1])), max(3, W // 90), LEG_RGB[leg], -1, cv2.LINE_AA)
    for k, (txt, col) in enumerate(((f"steppable 0-{PERCEIVE_TOP * 1e3:.0f} mm", (120, 230, 90)), ("edge", (235, 60, 60)),
                                    ("own legs", (170, 170, 170)), ("no depth", (40, 40, 40)), ("plain: unjudged", (255, 255, 255)))):
        x = 8 + sum(len(t) for t, _ in list(((f"steppable 0-{PERCEIVE_TOP * 1e3:.0f} mm", 0), ("edge", 0), ("own legs", 0),
                                             ("no depth", 0), ("plain: unjudged", 0)))[:k]) * 7 + 12 * k
        cv2.putText(out, txt, (x, H - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, txt, (x, H - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1, cv2.LINE_AA)
    return out


def drive(m: mujoco.MjModel, d: mujoco.MjData, seconds: float, vx: float) -> None:
    rollout(m, teleop_policy(TeleopController(), (vx, 0.0, 0.0)), d.time + seconds, settle=0.0,
            d=d, reset=False, fall_z=None)


def panel(rgb: np.ndarray, depth: np.ndarray, hm: Heightmap) -> np.ndarray:
    import cv2
    h, w = rgb.shape[:2]
    dvis = np.clip(depth / 3.0, 0, 1)
    dimg = cv2.applyColorMap((255 * (1 - dvis)).astype(np.uint8), cv2.COLORMAP_VIRIDIS)
    # heightmap: x forward = image up, y left = image left; 0..100 mm colour scale
    z = hm.z[::-1, ::-1]
    zc = np.clip(np.nan_to_num(z, nan=0.0) / 0.10, 0, 1)
    himg = cv2.applyColorMap((255 * zc).astype(np.uint8), cv2.COLORMAP_INFERNO)
    himg[np.isnan(z)] = (90, 90, 90)
    himg = cv2.resize(himg, (int(h * z.shape[1] / z.shape[0]), h), interpolation=cv2.INTER_NEAREST)
    out = np.hstack([cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), dimg, himg])
    for x0, label in ((0, "head camera RGB"), (w, "depth (near = bright, 0-3 m)"),
                      (2 * w, "heightmap 0-100 mm, grey = unseen")):
        cv2.putText(out, label, (x0 + 10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--obstacles", action="store_true", help="same as --world obstacles")
    ap.add_argument("--world", choices=list(WORLDS), default=None, help="terrain from sim/worlds.py")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--vx", type=float, default=0.0, help="walk forward at this speed before capturing")
    ap.add_argument("--seconds", type=float, default=1.0)
    a = ap.parse_args()

    m = load_scene(a.obstacles, a.world, a.seed)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    drive(m, d, a.seconds, a.vx)
    cam = Camera(m)
    rgb, depth, mask = cam.capture(d)
    hm = estimate(cam, d, depth, mask)

    obs = hm.observed
    print(f"robot at x {d.qpos[0]:.3f} m; observed {obs.mean():.0%} of the {MAP_X}x{MAP_Y} m map, "
          f"{(~mask).mean():.1%} of pixels are the robot's own legs")
    if a.obstacles or a.world == "obstacles":
        yaw = 2 * np.arctan2(d.qpos[6], d.qpos[3])
        for name, (x, y), half in OBSTACLES:
            lx, ly = to_level_frame(np.array([[x, y, 0.0]]), d.qpos[:2], yaw)[0, :2]
            print(f"  {name}: true top {2 * half[2] * 1000:.0f} mm, heightmap {hm.at(lx, ly) * 1000:.0f} mm")
    floor = hm.z[obs & (hm.z < 0.01)]
    print(f"  floor cells: {floor.size}, height {floor.mean() * 1000:+.1f} +- {floor.std() * 1000:.1f} mm")

    import cv2
    out = ROOT / "runs" / "camera_feed.png"
    out.parent.mkdir(exist_ok=True)
    cv2.imwrite(str(out), panel(rgb, depth, hm))
    print(f"wrote {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
