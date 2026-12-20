"""Gait table: speed versus stability for this robot, and a lookup for the controller.

    uv run python analysis/gait_table.py            # full sweep, ~1-2 min on 24 cores
    uv run python analysis/gait_table.py --quick    # coarse grid

Sweeps duty factor beta, cycle period T and stride L (foot travel during stance) for
straight walking along +x (between legs 0 and 5). Speed v = L / (beta * T).

Each candidate is checked in two stages:
  1. kinematic, over one cycle: reach and joint limits, servo speed, clearance between
     neighbouring feet, static stability margin (centre of mass vs support polygon,
     true COM from the MuJoCo model), feet overlapping on the ground at least
     control.yaml step_executor min_overlap_s ((beta - 0.5) * T: longer than foot contact
     takes to read, or a controller that waits for touchdown stalls at every step);
  2. MuJoCo (if stage 1 passes): achieved speed, peak torque, tilt, falls, and the
     stability margin measured from actual foot contacts (> 0 at the 5th percentile).

Writes results/gait_sweep.csv (every candidate), results/gait_table.csv (lookup: target
speed -> most stable passing gait). Plot with analysis/plot_gait_table.py.
"""
from __future__ import annotations

import argparse
import csv
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

from hexapod.gait import Gait, GaitParams, metachronal  # noqa: E402
from hexapod.kinematics import Geometry  # noqa: E402
from hexapod.stability import margin  # noqa: E402
from sim.rollout import CTRL_HZ, SETTLE, gait_policy, rollout, standard_probes  # noqa: E402,F401
from sim.runner import run_many, write_meta  # noqa: E402
from sim.scene import Scene, model  # noqa: E402

PARAMS = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
G = Geometry.load()
LIM = G.limits   # params.yaml joint_limits_deg, rad
MAX_SPEED = PARAMS["servo"]["max_speed"]
TAU_LIM = PARAMS["servo"]["torque_limit"]
STEP_HEIGHT = PARAMS["gait"]["step_height"]
MIN_CLEARANCE = PARAMS["gait"]["min_foot_gap"]   # m, between neighbouring feet
MIN_OVERLAP = float(yaml.safe_load((ROOT / "config" / "control.yaml").read_text())["step_executor"]["min_overlap_s"])
# pass criteria for the simulation stage
SPEED_TOL = 0.15       # achieved speed within +-15% of commanded
MAX_TILT_DEG = 10.0
TORQUE_HEADROOM = 0.8  # peak torque must stay below this fraction of the servo limit
# lookup rule: within MARGIN_BAND of the best margin at a speed, pick the lowest torque
MARGIN_BAND = 0.005    # m
SMOOTH = 0.1           # N*m of torque traded per 0.05 change in beta or 25% change in period


@dataclass
class Row:
    beta: float
    period: float
    stride: float
    v_cmd: float
    swing_time: float
    # kinematic stage
    kin_ok: bool = False
    kin_fail: str = ""
    max_joint_speed: float = np.nan     # rad/s
    min_clearance: float = np.nan       # m
    margin_kin: float = np.nan          # m, minimum over the cycle
    # simulation stage
    sim_ok: bool = False
    sim_fail: str = ""
    v_sim: float = np.nan
    drift_y: float = np.nan             # m/s sideways
    peak_torque: float = np.nan
    max_tilt_deg: float = np.nan
    margin_sim_p5: float = np.nan       # m, 5th percentile over steady walking
    passed: bool = False
    phases: tuple = field(default_factory=tuple)


# ---------------------------------------------------------------- worker state
_M = _D = None


def _init():
    global _M, _D
    if _M is None:
        _M = model(Scene())
        _D = mujoco.MjData(_M)


def _make_gait(beta: float, period: float) -> Gait:
    st = PARAMS["stance"]
    gp = GaitParams(period=period, beta=beta, step_height=STEP_HEIGHT, phase=metachronal(G, beta))
    return Gait(G, st["foot_reach"], st["body_height"], gp)


def _com_xy(q: np.ndarray, base_xy=(0.0, 0.0)) -> np.ndarray:
    d = _D
    d.qpos[:] = 0
    d.qpos[:2] = base_xy
    d.qpos[3] = 1.0
    d.qpos[7:] = q.ravel()
    mujoco.mj_kinematics(_M, d)
    mujoco.mj_comPos(_M, d)
    return d.subtree_com[_M.body("hub").id][:2].copy()


def kinematic(r: Row) -> None:
    _init()
    gait = _make_gait(r.beta, r.period)
    n = 240
    ts = np.linspace(0, r.period, n, endpoint=False)
    qs, feet = [], []
    try:
        for t in ts:
            f = gait.feet(t, r.v_cmd)
            feet.append(f)
            qs.append(gait.joints(t, r.v_cmd))
    except ValueError:
        r.kin_fail = "reach"
        return
    qs, feet = np.array(qs), np.array(feet)
    if np.any(qs < LIM[:, 0] + 1e-6) or np.any(qs > LIM[:, 1] - 1e-6):
        r.kin_fail = "joint_limit"
        return
    dq = np.diff(np.concatenate([qs, qs[:1]]), axis=0) / (r.period / n)
    r.max_joint_speed = float(np.abs(dq).max())
    nb = [(i, (i + 1) % G.n_legs) for i in range(G.n_legs)]
    r.min_clearance = float(min(np.linalg.norm(feet[:, a, :2] - feet[:, b, :2], axis=1).min() for a, b in nb))
    # static margin: planted feet = those in stance phase (body frame, body fixed at origin)
    ph = np.array(gait.p.phase)
    m = np.inf
    for k, t in enumerate(ts):
        s = (t / r.period + ph) % 1.0
        stance = s < r.beta
        m = min(m, margin(feet[k, stance, :2], _com_xy(qs[k])))
    r.margin_kin = float(m)
    if r.max_joint_speed > MAX_SPEED:
        r.kin_fail = "servo_speed"
    elif r.min_clearance < MIN_CLEARANCE:
        r.kin_fail = "clearance"
    elif r.margin_kin <= 0:
        r.kin_fail = "unstable"
    elif (r.beta - 0.5) * r.period < MIN_OVERLAP - 1e-9:
        r.kin_fail = "overlap"
    else:
        r.kin_ok = True


def simulate(r: Row) -> None:
    gait = _make_gait(r.beta, r.period)
    n_cycles = max(4, int(np.ceil(4.0 / r.period)))
    t_end = SETTLE + n_cycles * r.period
    res = rollout(model(Scene()), gait_policy(gait, r.v_cmd), t_end, t_meas=t_end - 2 * r.period,
                  probes=standard_probes(TAU_LIM))           # measure over the last two cycles
    if res["fell"]:
        r.sim_fail = "fell"
        return
    r.v_sim, r.drift_y = float(res["v_sim"]), float(res["drift_y"])
    r.peak_torque, r.max_tilt_deg, r.margin_sim_p5 = res["peak"], res["tilt"], res["margin_p5"]
    if abs(r.v_sim / r.v_cmd - 1) > SPEED_TOL:
        r.sim_fail = "speed"
    elif r.peak_torque > TORQUE_HEADROOM * TAU_LIM:
        r.sim_fail = "torque_headroom"
    elif r.max_tilt_deg > MAX_TILT_DEG:
        r.sim_fail = "tilt"
    elif r.margin_sim_p5 <= 0:      # from the touch sensors: fewer than 3 feet loaded, or COM outside
        r.sim_fail = "margin_sim"
    else:
        r.sim_ok = True


def evaluate(r: Row) -> Row:
    r.phases = tuple(round(p, 4) for p in metachronal(G, r.beta))
    kinematic(r)
    if r.kin_ok:
        simulate(r)
    r.passed = r.kin_ok and r.sim_ok
    return r


def grid(quick: bool) -> list[Row]:
    if quick:
        betas = [0.5, 2 / 3, 5 / 6]
        periods = [0.6, 1.0, 1.6, 2.4]
        strides = [round(x, 3) for x in np.linspace(0.05, 0.45, 4) * PARAMS["gait"]["stride_max"]]
    else:
        betas = [0.5, 0.55, 0.6, 2 / 3, 0.7, 0.75, 0.8, 5 / 6, 0.875]
        periods = [0.4, 0.5, 0.6, 0.7, 0.8, 1.0, 1.2, 1.5, 2.0, 2.5, 3.0]
        strides = [round(x, 3) for x in np.linspace(1 / 12, 1, 23) * PARAMS["gait"]["stride_max"]]
    rows = []
    for b in betas:
        for T in periods:
            for L in strides:
                rows.append(Row(beta=round(b, 4), period=T, stride=L,
                                v_cmd=round(L / (b * T), 5), swing_time=round((1 - b) * T, 4)))
    return rows


def lookup(rows: list[Row], step: float = 0.02) -> list[dict]:
    """Per target speed (gaits commanding within +-5% of it): take the best kinematic
    stability margin and keep every gait within MARGIN_BAND of it (margins plateau near
    140 mm, so this frees the choice). Then choose one gait per speed, jointly over all
    speeds, minimising peak torque plus a penalty for changing beta or period between
    neighbouring speeds (dynamic programming), so the controller's gait changes smoothly.
    """
    ok = [r for r in rows if r.passed]
    if not ok:
        return []
    vmax = max(r.v_cmd for r in ok)
    speeds, layers = [], []
    for v in np.arange(step, vmax + 1e-9, step):
        cands = [r for r in ok if abs(r.v_cmd - v) <= 0.05 * v]
        if not cands:
            continue
        top = max(r.margin_kin for r in cands)
        speeds.append(v)
        layers.append([r for r in cands if r.margin_kin >= top - MARGIN_BAND])
    if not layers:
        return []

    def change(a: Row, b: Row) -> float:
        return SMOOTH * (abs(a.beta - b.beta) / 0.05 + abs(np.log(a.period / b.period)) / np.log(1.25))

    cost = [np.array([r.peak_torque for r in layers[0]])]
    back = []
    for k in range(1, len(layers)):
        prev, cur = layers[k - 1], layers[k]
        trans = np.array([[cost[-1][i] + change(a, b) for i, a in enumerate(prev)] for b in cur])
        back.append(trans.argmin(axis=1))
        cost.append(trans.min(axis=1) + np.array([r.peak_torque for r in cur]))
    j = int(cost[-1].argmin())
    picks = [j]
    for bk in reversed(back):
        j = int(bk[j])
        picks.append(j)
    picks.reverse()

    out = []
    for v, layer, j in zip(speeds, layers, picks):
        best = layer[j]
        out.append({"v_target": round(v, 3), "beta": best.beta, "period": best.period,
                    "stride": best.stride, "v_cmd": best.v_cmd, "v_sim": round(best.v_sim, 4),
                    "margin_kin_mm": round(1000 * best.margin_kin, 1),
                    "margin_sim_p5_mm": round(1000 * best.margin_sim_p5, 1),
                    "peak_torque": round(best.peak_torque, 2),
                    "max_joint_speed": round(best.max_joint_speed, 2),
                    "n_candidates": len(layer)})
    return out


def write_csv(path: Path, dicts: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(dicts[0].keys()))
        w.writeheader()
        for row in dicts:
            w.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in row.items()})


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--jobs", type=int, default=None)
    a = ap.parse_args()
    rows = grid(a.quick)
    rows = run_many(evaluate, rows, workers=a.jobs)
    out = ROOT / "results"
    write_csv(out / "gait_sweep.csv", [asdict(r) for r in rows])
    write_meta(out / "gait_sweep.csv", rows=len(rows), quick=a.quick)
    table = lookup(rows)
    if table:
        write_csv(out / "gait_table.csv", table)
        write_meta(out / "gait_table.csv", rows=len(table), quick=a.quick)

    from collections import Counter
    fails = Counter((r.kin_fail or r.sim_fail or "passed") for r in rows)
    print(f"{len(rows)} candidates: " + ", ".join(f"{k} {v}" for k, v in fails.most_common()))
    print(f"wrote results/gait_sweep.csv" + (", results/gait_table.csv" if table else ""))
    if table:
        print(f"{'v m/s':>6} {'beta':>5} {'T s':>4} {'L m':>5} {'v_sim':>6} {'margin mm':>9} {'sim p5':>7} {'tau':>5}")
        for t in table:
            print(f"{t['v_target']:6.2f} {t['beta']:5.3f} {t['period']:4.1f} {t['stride']:5.2f} "
                  f"{t['v_sim']:6.3f} {t['margin_kin_mm']:9.1f} {t['margin_sim_p5_mm']:7.1f} {t['peak_torque']:5.2f}")


if __name__ == "__main__":
    main()
