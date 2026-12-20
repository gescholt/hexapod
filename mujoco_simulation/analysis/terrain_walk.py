"""Walking across each terrain world, per controller: what each one gets over.

    uv run python analysis/terrain_walk.py              # ~20 s on 24 cores; results/terrain_walk.csv
    uv run python analysis/terrain_walk.py --controllers blind planned --seeds 4

Each run starts at the origin, walks straight along +x at a fixed commanded speed, and
stops when the hub has passed the last feature by 0.3 m (crossed), strays more than 0.3 m sideways (off_course:
going round the obstacles, not over), tips past 45 deg (fell)
or runs out of time (stuck: 3x the time the commanded speed needs). Controllers:

  blind     teleop gait, open loop (the baseline)
  contact   step executor (hexapod/step_executor.py) on the robot's sensor readings: lands
            each foot on its contact state, default footholds, no camera
  planned   step executor plus foothold plans from the true terrain and true pose
            (sim/footholds.py FootholdPlanner on TerrainHeight): what foothold choice buys
  camera    the same planner on what the head depth camera has seen (TerrainMap, a height
            map with memory), still with the true pose
  odom      the camera planner with the robot's own pose estimate (hexapod/pose.py leg
            odometry: servo positions + contact state), nothing from the simulator's truth
  odom_imu  odom plus roll and pitch from an IMU (with a fixed bias; whether the robot has
            an IMU is open)
  ekf       the camera planner with hexapod/pose.py PoseEKF: feet, gyro heading, gravity
            tilt, slip gate (needs the IMU too)

Also the template for experiments on the sim stack: a job is (Scene, settings), evaluate()
is a top-level function returning a flat dict, sim.runner runs and records them.
"""
from __future__ import annotations

import argparse
import sys
from collections import defaultdict
from itertools import product
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.teleop import TeleopController  # noqa: E402
from sim.footholds import foothold_policy  # noqa: E402
from sim.rollout import Tilt, rollout, teleop_policy, tilt_deg  # noqa: E402
from sim.runner import run_many, write_rows  # noqa: E402
from sim.scene import Scene, features, model  # noqa: E402

WORLDS = ("flat", "slats", "rough", "rubble", "stones", "stones_hard", "stairs", "ramp")
CONTROLLERS = ("blind", "contact", "planned", "camera", "odom", "odom_imu", "ekf")
PLAN = {"contact": False, "planned": "truth", "camera": "camera", "odom": "odom", "odom_imu": "odom_imu", "ekf": "ekf"}
PAST = 0.3          # m beyond the far edge of the last feature
OFF_COURSE = 0.3    # m sideways from the start line: past this the robot is going round, not over
TIP_DEG = 45.0


def make_policy(scene: Scene, vx: float, controller: str):
    if controller == "blind":
        return teleop_policy(TeleopController(), (vx, 0.0, 0.0))
    return foothold_policy(scene, (vx, 0.0, 0.0), plan=PLAN[controller], seed=scene.seed)


def evaluate(job: tuple) -> dict:
    """job = (Scene, vx) or (Scene, vx, controller)."""
    scene, vx, controller = (*job, "blind") if len(job) == 2 else job
    m = model(scene)
    feats = features(scene)
    goal = max([f.pos[0] + max(f.size[:2]) for f in feats] + [1.0]) + PAST
    tipped, wide = [], [0.0]

    def until(d):
        wide[0] = max(wide[0], abs(d.qpos[1]))
        if tilt_deg(d) > TIP_DEG:
            tipped.append(True)
            return True
        return d.qpos[0] >= goal
    t_max = 3 * goal / vx
    pol = make_policy(scene, vx, controller)
    res = rollout(m, pol, t_max, settle=0.0, probes=[Tilt()], fall_z=None, until=until)
    x, y = float(res["x"]), float(res["y"])
    outcome = ("fell" if tipped else "off_course" if wide[0] > OFF_COURSE else
               "crossed" if x >= goal else "stuck")
    extra = getattr(pol, "executor", None)
    extra = {} if extra is None else {k: v for k, v in extra.counts.items() if k in ("misses", "planned", "ik_misses")}
    return {"controller": controller, "world": scene.world, "seed": scene.seed, "vx": vx, "outcome": outcome,
            "x": round(x, 3), **extra,
            "goal": round(goal, 3), "drift": round(wide[0], 3), "max_tilt": round(res["tilt"], 1),
            "t": round(res["t"], 2), "v_avg": round(x / res["t"], 4)}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--worlds", nargs="+", default=list(WORLDS))
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--speeds", type=float, nargs="+", default=[0.05])
    ap.add_argument("--controllers", nargs="+", default=list(CONTROLLERS), choices=CONTROLLERS)
    a = ap.parse_args()
    jobs = [(Scene(world=w, seed=s), v, c) for c, w, v, s in product(a.controllers, a.worlds, a.speeds, range(a.seeds))]
    rows = run_many(evaluate, jobs, chunksize=1)
    out = ROOT / "results" / "terrain_walk.csv"
    write_rows(out, rows, worlds=a.worlds, seeds=a.seeds, speeds=a.speeds, controllers=a.controllers)

    agg = defaultdict(list)
    for r in rows:
        agg[(r["world"], r["vx"], r["controller"])].append(r)
    print(f"{'world':8s} {'vx':>5s} {'controller':10s} crossed  worst tilt  worst drift  outcomes by seed")
    for (w, v, c), rs in sorted(agg.items(), key=lambda kv: (WORLDS.index(kv[0][0]) if kv[0][0] in WORLDS else 99,
                                                             kv[0][1], CONTROLLERS.index(kv[0][2]))):
        n = sum(r["outcome"] == "crossed" for r in rs)
        print(f"{w:8s} {v:5.2f} {c:10s} {n:3d}/{len(rs):<3d}  {max(r['max_tilt'] for r in rs):8.1f}   "
              f"{max(r['drift'] for r in rs):8.2f} m   " + " ".join(r["outcome"] for r in rs))
    print(f"wrote {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
