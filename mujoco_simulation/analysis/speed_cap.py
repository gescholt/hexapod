"""How much twist the firmware gait can take at each step period before the servos stall
or the robot loses static support: the data behind the firmware's twist cap.

    uv run python analysis/speed_cap.py                      # tripod, p1 servos -> results/speed_cap.csv
    uv run python analysis/speed_cap.py --servo stock        # -> results/speed_cap_stock.csv
    uv run python analysis/speed_cap.py --gait ripple        # -> results/speed_cap_ripple.csv
    uv run python analysis/speed_cap.py --report results/speed_cap.csv

For each speed setting (step period 60..120 ms), direction (forward, back, sideways,
diagonal, turn, curve) and command magnitude 0.1..1.0, the firmware GaitPipeline (C++ in
the loop, built from ../firmware/openrb150) walks the model. Servos: "p1" = the profile the
firmware writes while arming (Protocol 1.0, 5.76 rad/s, 38 rad/s^2), or "stock". A run
passes when servo saturation is at most SAT_MAX and the 5th-percentile static margin is at
least MARGIN_MIN. The summary gives, per step period and direction, the largest magnitude
whose run and every smaller one pass.

Committed results and the firmware they ran on:
- the cap's numbers (80 ms floor, 30 -> 60 mm stroke between 80 and 120 ms) came from this
  sweep on the firmware without the cap, p1 servos;
- speed_cap_stock.csv: firmware without the cap, stock servos (raw limits for comparison);
- speed_cap.csv, speed_cap_ripple.csv, speed_cap_wave.csv: firmware with the cap
  (branch firmware/movement-quality), p1 servos: the check that the cap holds.
"""

from __future__ import annotations

import argparse
import csv
import sys
from dataclasses import dataclass
from itertools import product
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from analysis.robot_predict import STEP_H, STRIDE, T_END, T_FROM, TAU_LIM  # noqa: E402
from sim.firmware import Firmware, build  # noqa: E402
from sim.firmware_gait import step_period  # noqa: E402
from sim.rollout import CTRL_HZ, Margin, Tilt, Torque, rollout, rpy  # noqa: E402
from sim.runner import run_many, write_rows  # noqa: E402
from sim.scene import Scene, model  # noqa: E402

SAT_MAX = 0.02       # share of steps with a servo at stall
MARGIN_MIN = 0.03    # m, 5th percentile static margin (healthy walking is ~0.08)
SERVOS = {"p1": Scene(profile_accel=38.0), "stock": Scene(profile_velocity=0.0, profile_accel=0.0)}
DIRECTIONS = {       # unit command (forward, left, yaw CCW), scaled by the magnitude
    "forward": (1.0, 0.0, 0.0), "back": (-1.0, 0.0, 0.0), "left": (0.0, 1.0, 0.0),
    "diagonal": (2 ** -0.5, 2 ** -0.5, 0.0), "turn": (0.0, 0.0, 1.0),
    "curve": (2 ** -0.5, 0.0, 2 ** -0.5),
}
SPEEDS = (0, 43, 85, 128, 170, 213, 255)            # step 120, 107, 93, 80, 73, 67, 60 ms
MAGNITUDES = tuple(round(0.1 * k, 2) for k in range(1, 11))
RESULTS = ROOT / "results"


@dataclass(frozen=True)
class Job:
    direction: str
    magnitude: float
    speed_x255: int
    servo: str = "p1"
    gait: str = "tripod"


def evaluate(job: Job) -> dict:
    twist = tuple(job.magnitude * c for c in DIRECTIONS[job.direction])
    fw = Firmware()
    fw.set_gait(job.gait)
    fw.set_params(132, round(1e3 * STRIDE), round(1e3 * STEP_H), 159, job.speed_x255)
    fw.set_twist(*twist)
    dt_ms = round(1000 / CTRL_HZ)
    track = []

    def policy(t, d):
        track.append((t, d.qpos[0], d.qpos[1], rpy(d)[2]))
        q, _, _, _ = fw.update(dt_ms)
        return q

    res = rollout(model(SERVOS[job.servo]), policy, T_END, settle=0.0, t_meas=T_FROM,
                  probes=[Torque(TAU_LIM), Tilt(), Margin()], fall_z=None)
    tr = np.array(track)
    tr = tr[tr[:, 0] >= T_FROM]
    dt = tr[-1, 0] - tr[0, 0]
    yaw = np.unwrap(tr[:, 3])
    ok = res["sat"] <= SAT_MAX and res["margin_p5"] >= MARGIN_MIN
    return {"direction": job.direction, "magnitude": job.magnitude, "speed_x255": job.speed_x255,
            "step_ms": round(1e3 * step_period(job.speed_x255)), "servo": job.servo,
            "gait": job.gait,
            "speed_sim": round(float(np.hypot(*(tr[-1, 1:3] - tr[0, 1:3])) / dt), 4),
            "wz_sim": round((yaw[-1] - yaw[0]) / dt, 3),
            "peak": round(res["peak"], 2), "sat": round(res["sat"], 3),
            "margin_p5": round(res["margin_p5"], 4), "max_tilt": round(res["tilt"], 1),
            "pass": int(ok)}


def summarise(rows: list[dict]) -> None:
    print(f"\nlargest passing magnitude (sat <= {SAT_MAX:.0%}, margin p5 >= {1e3 * MARGIN_MIN:.0f} mm)")
    dirs = [d for d in DIRECTIONS if any(r["direction"] == d for r in rows)]
    print(f"{'step ms':>7s} " + " ".join(f"{d:>9s}" for d in dirs))
    for step in sorted({int(r["step_ms"]) for r in rows}, reverse=True):
        cells = []
        for d in dirs:
            runs = sorted((float(r["magnitude"]), int(r["pass"])) for r in rows
                          if r["direction"] == d and int(r["step_ms"]) == step)
            best = 0.0
            for mag, ok in runs:
                if not ok:
                    break
                best = mag
            cells.append(f"{best:9.1f}")
        print(f"{step:7d} " + " ".join(cells))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--servo", choices=list(SERVOS), default="p1", help="servo chain (default p1)")
    ap.add_argument("--gait", default="tripod", help="firmware gait: tripod, ripple, wave")
    ap.add_argument("--report", type=Path, default=None, help="summarise an existing CSV instead")
    args = ap.parse_args()
    if args.report:
        summarise(list(csv.DictReader(args.report.open())))
        return
    build()
    jobs = [Job(d, m, s, args.servo, args.gait) for d, m, s in product(DIRECTIONS, MAGNITUDES, SPEEDS)]
    rows = run_many(evaluate, jobs)
    tag = "".join(f"_{x}" for x in (args.servo, args.gait) if x not in ("p1", "tripod"))
    out = RESULTS / f"speed_cap{tag}.csv"
    write_rows(out, rows, stride=STRIDE, step_height=STEP_H, t_end=T_END, t_from=T_FROM,
               sat_max=SAT_MAX, margin_min=MARGIN_MIN)
    summarise(rows)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
