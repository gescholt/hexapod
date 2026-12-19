"""Plot results/gait_table.png from results/gait_sweep.csv and results/gait_table.csv.

    uv run python analysis/plot_gait_table.py

Two panels on one speed axis: static stability margin, and peak servo torque. Grey dots
are every gait that passed all checks; the blue line is the chosen lookup.
"""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
RES = ROOT / "results"

TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
CONTEXT, SERIES = "#b8b8b8", "#257de0"


def load(name: str) -> list[dict]:
    with (RES / name).open() as f:
        return list(csv.DictReader(f))


def main() -> None:
    sweep = [r for r in load("gait_sweep.csv") if r["passed"] == "True"]
    table = load("gait_table.csv")
    tau_lim = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())["servo"]["torque_limit"]

    sv = np.array([float(r["v_cmd"]) for r in sweep])
    sm = np.array([1000 * float(r["margin_kin"]) for r in sweep])
    st = np.array([float(r["peak_torque"]) for r in sweep])
    tv = np.array([float(r["v_target"]) for r in table])
    tm = np.array([float(r["margin_kin_mm"]) for r in table])
    tt = np.array([float(r["peak_torque"]) for r in table])
    bands = [(float(r["beta"]), float(r["period"])) for r in table]

    plt.rcParams.update({"font.size": 10, "text.color": TEXT, "axes.labelcolor": TEXT2,
                         "xtick.color": TEXT2, "ytick.color": TEXT2, "axes.edgecolor": GRID})
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 7.2), sharex=True,
                                 gridspec_kw={"height_ratios": [3, 2], "hspace": 0.12})
    for ax in (a1, a2):
        ax.grid(True, color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)

    # margin panel
    a1.scatter(sv, sm, s=9, color=CONTEXT, lw=0, zorder=1)
    a1.plot(tv, tm, color=SERIES, lw=2, zorder=3)
    a1.scatter(tv, tm, s=64, color=SERIES, edgecolor="white", lw=2, zorder=4)
    a1.set_ylabel("Static stability margin (mm)")
    lo, hi = sm.min() - 10, max(sm.max(), tm.max()) + 22   # headroom for band labels
    a1.set_ylim(lo, hi)
    a1.text(0.008, lo + 3, "grey: all passing gaits", color=TEXT2, ha="left", fontsize=9)
    a1.text(tv[-1] + 0.006, tm[-1], "chosen gait", color=TEXT, va="center", fontsize=9)
    # label each band once, at its first speed
    prev, last_v = None, -1.0
    for v, m, b in zip(tv, tm, bands):
        if b != prev and v - last_v >= 0.035:   # skip short bands whose label would collide
            last_v = v
            a1.annotate(f"β {b[0]:.2f}\nT {b[1]:g} s", (v, m), xytext=(0, 12), textcoords="offset points",
                        ha="center", va="bottom", fontsize=8, color=TEXT2)
        prev = b
    a1.set_title(f"Margin {tm[0]:.0f} mm at walking pace, {tm[-1]:.0f} mm at the top speed of {tv[-1]:.2f} m/s",
                 loc="left", fontsize=12, color=TEXT, pad=12)

    # torque panel
    a2.scatter(sv, st, s=9, color=CONTEXT, lw=0, zorder=1)
    a2.plot(tv, tt, color=SERIES, lw=2, zorder=3)
    a2.scatter(tv, tt, s=64, color=SERIES, edgecolor="white", lw=2, zorder=4)
    for y, lab in ((tau_lim, f"assumed servo limit {tau_lim:g} N·m"),
                   (0.8 * tau_lim, f"80% headroom cap {0.8 * tau_lim:.2f} N·m")):
        a2.axhline(y, color=TEXT2, lw=1, ls=(0, (4, 3)), zorder=2)
        a2.text(0.005, y + 0.015 * tau_lim, lab, color=TEXT2, fontsize=8, va="bottom")
    a2.set_ylabel("Peak servo torque (N·m)")
    a2.set_ylim(0, 1.12 * tau_lim)
    a2.set_xlabel("Commanded forward speed (m/s)")
    a2.set_xlim(0, np.ceil(1.08 * max(tv.max(), sv.max()) / 0.05) * 0.05)

    fig.text(0.01, 0.005, "Simulated, MuJoCo model built from the HexNav URDF (CAD masses, MX-28 servos); Jetson, camera and battery masses assumed. "
             "Walking along +x (between two legs). Full data: results/gait_sweep.csv, results/gait_table.csv",
             fontsize=7.5, color=TEXT2)
    out = RES / "gait_table.png"
    fig.savefig(out, dpi=150, bbox_inches="tight", facecolor="white")
    print(f"wrote {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
