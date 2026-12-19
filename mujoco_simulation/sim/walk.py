"""Stand, then walk with an open-loop gait in MuJoCo; log telemetry; optionally record video.

    uv run python sim/walk.py                         # tripod, 0.05 m/s forward, 6 s
    uv run python sim/walk.py --vx 0 --wz 0.3         # turn in place
    uv run python sim/walk.py --gait wave --video     # also writes runs/<name>.mp4
    uv run python sim/walk.py --world stones_hard --seed 1 --controller planned --seconds 40 --video

--controller: open (default; the open-loop gait), contact (step executor landing on the
robot's contact sensing), planned (step executor + footholds from the true terrain) or
camera (the same, footholds from what the head depth camera has seen) or odom (camera
footholds with the robot's own leg-odometry pose instead of the true one);
see analysis/terrain_walk.py. contact/planned walk straight along +x at --vx.

Telemetry columns: see hexapod/telemetry.py. Output goes to runs/ (git-ignored).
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
import yaml  # noqa: E402

from hexapod.gait import TRIPOD, Gait, GaitParams, metachronal  # noqa: E402
from hexapod.kinematics import Geometry, stance_radius  # noqa: E402
from hexapod.telemetry import TelemetryWriter  # noqa: E402
from sim.rollout import gait_policy, rollout  # noqa: E402
from sim.worlds import WORLDS, build  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--vx", type=float, default=0.05)
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--gait", choices=["tripod", "wave"], default="tripod")
    ap.add_argument("--period", type=float, default=None)
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--world", choices=list(WORLDS), default="flat", help="terrain from sim/worlds.py")
    ap.add_argument("--controller", choices=["open", "contact", "planned", "camera", "odom"], default="open")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()

    params = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
    g = Geometry.load()
    if a.gait == "tripod":
        gp = GaitParams(period=a.period or 1.2, beta=0.5, phase=TRIPOD, step_height=params["gait"]["step_height"])
    else:
        gp = GaitParams(period=a.period or 2.4, beta=5 / 6 + 0.02, phase=metachronal(g, 5 / 6), step_height=params["gait"]["step_height"])
    st = params["stance"]
    gait = Gait(g, st["foot_reach"], st["body_height"], gp)

    m = build(a.world, a.seed)[0]
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)

    name = (f"{a.gait if a.controller == 'open' else a.controller}_vx{a.vx:g}_vy{a.vy:g}_wz{a.wz:g}"
            + ("" if a.world == "flat" else f"_{a.world}{a.seed}"))
    out_dir = ROOT / "runs"
    out_dir.mkdir(exist_ok=True)
    tw = TelemetryWriter(out_dir / f"{name}.csv", n_legs=g.n_legs)
    frames, renderer = [], (mujoco.Renderer(m, 360, 640) if a.video else None)
    cam = mujoco.MjvCamera()
    cam.type, cam.distance, cam.elevation, cam.azimuth = mujoco.mjtCamera.mjCAMERA_TRACKING, 3.6 * stance_radius(g, st["foot_reach"]), -22, 135
    cam.trackbodyid = m.body("hub").id

    settle = 1.0
    touch = [m.sensor(f"foot{i}_touch").adr[0] for i in range(g.n_legs)]
    n = [0]

    def record(d):
        n[0] += 1
        if n[0] % 10 == 0:                                            # 50 Hz log
            tw.write(d.time, d.qpos[:7], d.qpos[7:], d.ctrl, d.actuator_force,
                     d.sensordata[touch] > 1e-3)
        if renderer and len(frames) < d.time * 30:
            renderer.update_scene(d, camera=cam)
            frames.append(renderer.render())

    if a.controller == "open":
        policy = gait_policy(gait, a.vx, a.vy, a.wz)
    else:
        from sim.footholds import foothold_policy
        from sim.scene import Scene
        policy = foothold_policy(Scene(world=a.world, seed=a.seed), (a.vx, 0.0, 0.0),
                                 plan={"contact": False, "planned": "truth", "camera": "camera", "odom": "odom"}[a.controller], seed=a.seed)
    rollout(m, policy, settle + a.seconds, settle=settle, d=d,
            reset=False, fall_z=None, on_step=record)
    tw.close()

    base = tw.rows_array()
    x0 = base[np.searchsorted(base[:, 0], settle), 1:4]
    x1 = base[-1, 1:4]
    tilt = np.rad2deg(np.max(np.abs(base[:, 8:10]), axis=0))
    print(f"{name}: moved dx={x1[0]-x0[0]:+.3f} dy={x1[1]-x0[1]:+.3f} m in {a.seconds:g} s "
          f"(commanded {a.vx * a.seconds:+.3f}, {a.vy * a.seconds:+.3f}); "
          f"body z {x1[2]:.3f} m; max |roll|,|pitch| {tilt[0]:.1f},{tilt[1]:.1f} deg; "
          f"peak servo torque {base[:, tw.cols.index('tau_max')].max():.2f} N*m "
          f"(limit {params['servo']['torque_limit']})")
    print(f"telemetry: {tw.path.relative_to(ROOT)}")
    if frames:
        import cv2
        vp = out_dir / f"{name}.mp4"
        vw = cv2.VideoWriter(str(vp), cv2.VideoWriter_fourcc(*"mp4v"), 30, (640, 360))
        for fr in frames:
            vw.write(cv2.cvtColor(fr, cv2.COLOR_RGB2BGR))
        vw.release()
        print(f"video: {vp.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
