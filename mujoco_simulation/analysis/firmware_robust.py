"""Firmware tripod settings that pass whatever the real servos turn out to be.

    uv run python analysis/firmware_robust.py          # ~4 min on 24 cores; results/firmware_robust.csv

The servo stiffness and damping in params.yaml are guesses, and earlier runs showed the
best gait setting flips with them (hex-coc.6). Until the step-response log lands
(hex-3hv.10, analysis/servo_fit.py), recommend only settings that pass the gait-table
checks for every plausible servo:

  kp       10, 20, 40 N*m/rad   (half, our guess, double)
  damping  0.3, 0.4, 0.55 N*m*s/rad  (around stall torque / no-load speed = 0.43)

Searched: step period 60..120 ms (the firmware's range), stride 30..80 mm (its maximum),
step height 10..30 mm, and the swing shapes from analysis/firmware_tripod.py. Step
period, stride and step height are firmware settings; any path but "firmware" needs a
code change in their gait engine.

Pass = not fallen, peak torque <= 80% of stall, commanded joint speed <= servo maximum,
tilt < 10 deg, walked speed within 15% of commanded, 5th-percentile stability margin > 0.
"""
from __future__ import annotations

import sys
from itertools import product
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from analysis.firmware_tripod import PATHS, P, TAU_LIM, run  # noqa: E402
from analysis.gait_table import MAX_TILT_DEG, TORQUE_HEADROOM  # noqa: E402
from sim.runner import run_many, write_rows  # noqa: E402
from sim.scene import Scene  # noqa: E402

KPS = (10.0, 20.0, 40.0)
DAMPINGS = (0.3, 0.4, 0.55)
SERVOS = list(product(KPS, DAMPINGS))
NOMINAL = (P["servo"]["kp"], P["servo"]["damping"])
TAUS_MS = range(60, 121, 10)
STRIDES_MM = range(30, 81, 10)
HEIGHTS_MM = (10, 15, 20, 25, 30)
CAP = TORQUE_HEADROOM * TAU_LIM
VMAX = P["servo"]["max_speed"]
MIN_PRACTICAL_STEP_MM = 15     # below this a real floor (cables, rug edges) will catch the feet


def passes(r: dict) -> bool:
    return (not r["fell"] and r["peak"] <= CAP and r["dq"] <= VMAX and r["tilt"] < MAX_TILT_DEG
            and abs(r["v_sim"] / r["v_cmd"] - 1) <= 0.15 and r["margin_p5"] > 0)


def job(a: tuple) -> dict:
    path, tau_ms, stride_mm, h_mm, kp, damping = a
    r = run(tau_ms / 1000, stride_mm / 1000, step_h=h_mm / 1000, path=path,
            scene=Scene(kp=kp, damping=damping))
    row = dict(path=path, step_ms=tau_ms, stride_mm=stride_mm, step_height_mm=h_mm, kp=kp, damping=damping,
               v_cmd=stride_mm / 1000 / (4 * tau_ms / 1000), passed=passes(r))
    if not r["fell"]:
        row.update(v_sim=r["v_sim"], peak=r["peak"], dq=r["dq"], tilt=r["tilt"], margin_p5=r["margin_p5"],
                   sat=r["sat"])
    return row


def main() -> None:
    grid = list(product(PATHS, TAUS_MS, STRIDES_MM, HEIGHTS_MM, KPS, DAMPINGS))
    rows = run_many(job, grid)
    out = ROOT / "results" / "firmware_robust.csv"
    keys = ["path", "step_ms", "stride_mm", "step_height_mm", "kp", "damping", "v_cmd", "passed",
            "v_sim", "peak", "dq", "tilt", "margin_p5", "sat"]
    write_rows(out, rows, keys, kps=KPS, dampings=DAMPINGS)

    by_setting: dict[tuple, list[dict]] = {}
    for r in rows:
        by_setting.setdefault((r["path"], r["step_ms"], r["stride_mm"], r["step_height_mm"]), []).append(r)

    def summary(s: tuple, rs: list[dict]) -> str:
        ok = [r for r in rs if not np.isnan(r.get("peak", np.nan))]
        worst_peak = max(r["peak"] for r in ok) if ok else np.nan
        worst_margin = min(r["margin_p5"] for r in ok) if ok else np.nan
        n = sum(r["passed"] for r in rs)
        return (f"{rs[0]['v_cmd']:.3f} m/s  {s[1]:3d} ms/step, {s[2]} mm stride, {s[3]} mm step   "
                f"passes {n}/{len(rs)} servos; worst peak {worst_peak:.2f} N*m, worst margin {1000 * worst_margin:.0f} mm")

    print(f"{len(grid)} runs: {len(by_setting)} settings x {len(SERVOS)} servo variants "
          f"(kp {KPS}, damping {DAMPINGS}); nominal kp {NOMINAL[0]}, damping {NOMINAL[1]}\n")
    for min_h, label in ((0, "any step height"), (MIN_PRACTICAL_STEP_MM, f"step height >= {MIN_PRACTICAL_STEP_MM} mm")):
        print(f"Fastest setting, {label}:")
        for path in PATHS:
            cand = {s: rs for s, rs in by_setting.items() if s[0] == path and s[3] >= min_h}
            robust = [(rs[0]["v_cmd"], -s[3], s) for s, rs in cand.items() if all(r["passed"] for r in rs)]
            nominal = [(rs[0]["v_cmd"], -s[3], s) for s, rs in cand.items()
                       if any(r["passed"] and (r["kp"], r["damping"]) == NOMINAL for r in rs)]
            for tag, lst in (("robust ", robust), ("nominal", nominal)):
                if lst:
                    s = max(lst)[2]
                    print(f"  {path:12s} {tag}  {summary(s, by_setting[s])}")
                else:
                    print(f"  {path:12s} {tag}  none")
        print()
    # Firmware default for reference
    s = ("firmware", 80, 60, 30)
    print(f"Firmware default for reference: {summary(s, by_setting[s])}")
    print(f"\nwrote {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
