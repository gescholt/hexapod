"""Live view of the real Orbbec Gemini 336 next to the height map the sim would build.

    python tools/real_camera.py                 # window: colour | depth | height map
    python tools/real_camera.py --pitch 30 --height 0.17

Reads the camera's plain UVC streams (no Orbbec SDK, no sudo): depth = the Z16 device,
colour = the YUYV/MJPEG device, found by name and format. Depth pixels become points
with pinhole intrinsics from the field of view (approximate: the SDK has the calibrated
ones), are placed as if the camera were on the robot (params.yaml mount: pitched
`--pitch` deg down, `--height` m above the floor), and are fused into the same
hexapod.terrain.TerrainMap the sim's CameraMapper uses. Top view: x forward (up in the
image), y left; colour = height above the floor.

Keys: q quit, s save a snapshot (PNG + depth .npy) to runs/, r reset the map,
[ ] pitch -/+ 1 deg.

Needs `linuxpy` and an OpenCV with a GUI (`opencv-python`, not the sim's headless one),
so run it from its own environment, e.g.
    uv run --no-project --with linuxpy --with opencv-python --with numpy \
        python tools/real_camera.py
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from linuxpy.video.device import BufferType, Device, PixelFormat

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.terrain import TerrainMap

W, H = 640, 360                # depth size the sim renders (params.yaml camera.resolution);
                               # 640 x 400 cannot see closer than 0.25 m
HFOV, VFOV = 90.0, 59.7        # Gemini 336 depth, deg (params.yaml; approximate intrinsics)
MIN_RANGE = 0.12               # m (params.yaml sensors.depth.min_range)
VIEW = (0.0, 1.5, -0.75, 0.75)  # height-map window: x forward, y left, m
CELL = 0.01


def find_devices() -> tuple[int, int]:
    """(depth id, colour id) among /dev/video* by name and pixel format."""
    depth = colour = None
    for p in sorted(Path("/sys/class/video4linux").glob("video*")):
        if "Orbbec" not in (p / "name").read_text():
            continue
        i = int(p.name[5:])
        try:
            with Device.from_id(i) as d:
                fmts = {f.pixel_format for f in d.info.formats}
        except OSError:
            continue
        if PixelFormat.Z16 in fmts and depth is None:
            depth = i
        if PixelFormat.YUYV in fmts and colour is None:
            colour = i
    if depth is None:
        raise SystemExit("no Orbbec depth stream (Z16) found; is the camera plugged in?")
    return depth, colour


def intrinsics() -> tuple[float, float, float, float]:
    fx = (W / 2) / np.tan(np.radians(HFOV / 2))
    fy = (H / 2) / np.tan(np.radians(VFOV / 2))
    return fx, fy, W / 2, H / 2


def to_points(z_mm: np.ndarray, pitch_deg: float, height: float, step: int = 2) -> np.ndarray:
    """Depth image -> points (N, 3) in a robot-like frame: x forward, y left, z up from the
    floor, camera `height` m up and pitched `pitch_deg` down."""
    fx, fy, cx, cy = intrinsics()
    v, u = np.mgrid[0:H:step, 0:W:step]
    zc = z_mm[::step, ::step].astype(float) / 1000.0
    ok = (zc >= MIN_RANGE) & (zc < 3.0)
    zc, u, v = zc[ok], u[ok], v[ok]
    xc, yc = (u - cx) / fx * zc, (v - cy) / fy * zc          # optical: x right, y down, z fwd
    X, Y, Z = zc, -xc, -yc                                  # unpitched: x fwd, y left, z up
    p = np.radians(pitch_deg)
    Xp = X * np.cos(p) + Z * np.sin(p)
    Zp = -X * np.sin(p) + Z * np.cos(p)
    return np.column_stack([Xp, Y, Zp + height])


def height_view(tm: TerrainMap, scale: int = 3) -> np.ndarray:
    x0, x1, y0, y1 = VIEW
    ix, iy = tm._index(np.array([x0, x1]), np.array([y0, y1]))
    z = tm.z[ix[0]:ix[1], iy[0]:iy[1]]                      # rows x, cols y
    img = np.flipud(np.fliplr(z))                           # x up, y left -> image left
    lo, hi = -0.05, 0.25
    vis = cv2.applyColorMap(np.clip((img - lo) / (hi - lo) * 255, 0, 255).astype(np.uint8),
                            cv2.COLORMAP_TURBO)
    vis[np.isnan(img)] = 40
    vis = cv2.resize(vis, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    for d in (0.5, 1.0):                                    # range rings every 0.5 m
        r = int(d / CELL * scale)
        c = (vis.shape[1] // 2, vis.shape[0] - 1)
        cv2.circle(vis, c, r, (255, 255, 255), 1)
    cv2.putText(vis, f"height {lo*100:.0f}..{hi*100:.0f} cm, rings 0.5/1.0 m", (5, 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return vis


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--pitch", type=float, default=30.0, help="camera pitch down, deg")
    ap.add_argument("--height", type=float, default=0.17, help="camera above the floor, m")
    ap.add_argument("--no-window", action="store_true", help="save one snapshot and exit")
    a = ap.parse_args()

    di, ci = find_devices()
    print(f"depth /dev/video{di}, colour /dev/video{ci}")
    cap = cv2.VideoCapture(ci, cv2.CAP_V4L2) if ci is not None else None
    tm = TerrainMap(cell=CELL, half_size=2.0, quantile=0.5)
    out = ROOT / "runs"
    t0, n, pitch = time.time(), 0, a.pitch
    with Device.from_id(di) as d:
        d.set_format(BufferType.VIDEO_CAPTURE, W, H, "Z16 ")
        for frame in d:
            z = np.frombuffer(bytes(frame), np.uint16)[: W * H].reshape(H, W)
            n += 1
            t = time.time() - t0
            pts = to_points(z, pitch, a.height)
            tm.insert(pts, t=t, origin=np.array([0.0, 0.0, a.height]))
            dep = cv2.applyColorMap(cv2.convertScaleAbs(np.clip(z, 0, 3000), alpha=255 / 3000),
                                    cv2.COLORMAP_TURBO)
            dep[z == 0] = 0
            col = None
            if cap is not None:
                ok, col = cap.read()
                col = cv2.resize(col, (W, H)) if ok else None
            hv = height_view(tm)
            hv = cv2.resize(hv, (int(hv.shape[1] * H / hv.shape[0]), H))
            panes = [p for p in (col, dep, hv) if p is not None]
            img = np.hstack(panes)
            centre = np.median(z[H // 2 - 10:H // 2 + 10, W // 2 - 10:W // 2 + 10])
            cv2.putText(img, f"{n / max(t, 1e-3):.0f} fps  centre {centre:.0f} mm  pitch {pitch:.0f} deg",
                        (5, H - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            key = -1
            if a.no_window:
                if n < 15:
                    continue
                key = ord("s")
            else:
                cv2.imshow("Gemini 336: colour | depth | height map", img)
                key = cv2.waitKey(1) & 0xFF
            if key == ord("s"):
                out.mkdir(exist_ok=True)
                stem = out / time.strftime("camera_%H%M%S")
                cv2.imwrite(f"{stem}.png", img)
                np.save(f"{stem}_depth.npy", z)
                print("saved", f"{stem}.png")
            if key == ord("r"):
                tm = TerrainMap(cell=CELL, half_size=2.0, quantile=0.5)
            if key == ord("["):
                pitch -= 1
                tm = TerrainMap(cell=CELL, half_size=2.0, quantile=0.5)
            if key == ord("]"):
                pitch += 1
                tm = TerrainMap(cell=CELL, half_size=2.0, quantile=0.5)
            if key == ord("q") or a.no_window:
                break
    if cap is not None:
        cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
