"""Benchmark tiers: one runner, fixed scenarios, one row format, pass targets.

    uv run python analysis/bench.py --tier B0 B1 --size smoke      # < 1 min each; runs/bench_*_smoke.csv
    uv run python analysis/bench.py --tier B1 --size full           # held-out layouts; results/bench_B1.csv
    uv run python analysis/bench.py --tier B1 --report              # summary of the last full run, no sim

Tiers (each answers one question; later tiers assume the earlier ones pass):

  B0 gait       Does it walk as commanded? Flat floor, forward / sideways / turn / curve /
                diagonal / backward, 12 s. Body-frame speed and yaw rate over 2-12 s vs the
                command. Pass: speed error <= 10% of max(|v_cmd|, 0.05 m/s), yaw-rate error
                <= 10% of max(|wz_cmd|, 0.2 rad/s), tilt < 10 deg, no fall.
  B1 terrain    Can it get over things? The 8 terrain worlds walked straight at 0.05/0.1/0.15
                m/s, terrain_walk's rules (crossed / off_course / stuck / fell). Pass (planned,
                camera, odom_imu, ekf): all crossed at <= 0.1 m/s, >= 95% at 0.15. blind and
                contact are baselines without a target.
  B2 sensing    Does it survive worse sensors? ekf on stones, stones_hard, stairs, rubble at
                0.1 m/s with a camera mount error (with and without calibration), IMU biases
                x2, depth noise x2, foot contact 1.5x slower, camera at 3 Hz, camera frames 120 ms
                late, frames mapped without their timestamps, and all of them
                at once (calibrated). Pass: >= 95% crossed per variant (the uncalibrated mount
                error is reported, no target).
  B3 robustness Is there margin for the real robot? planned and ekf on stones, stairs, rubble
                at 0.1 m/s across the 9 servo variants (kp 10/20/40 x damping 0.3/0.4/0.55),
                +20% payload at the hub, foot friction 0.5 and 0.7 (nominal 0.8), 100 ms
                Jetson link delay, 10 / 30 ms servo delay (after the 50 Hz bus), 1 deg gear
                play, 0.08 N*m joint friction. Pass: >= 90% crossed in the worst variant.

B4 (goal navigation) and B5 (long multi-terrain missions) need the navigation stack:
beads under the navigation epic.

Sizes: smoke = a few runs per tier, for the test suite and quick checks (dev layouts);
full = the reported numbers, on the held-out layouts 100..115 (--split dev for 0..7 while
tuning). Full results go to results/bench_<tier>.csv with provenance; smoke to runs/.

Every row carries the same metrics where they apply: outcome, x, drift, max_tilt,
margin_p5 (static margin, 5th percentile, from the touch sensors), sat (share of physics
steps with a servo at its torque limit), executor counts (planned, misses, ik_misses, held),
pose error of the robot's own estimate (max and final, xy / z / yaw), landing error of
planned footholds (latched height - planned height: mean and mean |.|), map - foot height
(foot probes, B2).
"""
from __future__ import annotations

import argparse
import copy
import csv
import sys
from collections import defaultdict
from dataclasses import dataclass
from itertools import product
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from analysis.terrain_walk import OFF_COURSE, PAST, TIP_DEG, WORLDS  # noqa: E402
from hexapod.teleop import TeleopController  # noqa: E402
from sim.footholds import LINK_LATENCY, PLAN_MODES, foothold_policy  # noqa: E402
from sim.rollout import Margin, Tilt, Torque, rollout, rpy, teleop_policy, tilt_deg  # noqa: E402
from sim.runner import run_many, write_rows  # noqa: E402
from sim.scene import Scene, features, model  # noqa: E402
from sim.sensors import Sensors  # noqa: E402

P = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
TORQUE_LIMIT = float(P["servo"]["torque_limit"])
CONTROLLERS = ("blind", *PLAN_MODES)
CAMERA = ("camera", "odom", "odom_imu", "ekf")
SPLITS = {"dev": tuple(range(8)), "test": tuple(range(100, 116))}

# ---------------------------------------------------------------- B0: commands on flat
B0_T, B0_FROM = 12.0, 2.0
B0_CMDS = {"fwd_0.05": (0.05, 0.0, 0.0), "fwd_0.10": (0.10, 0.0, 0.0), "fwd_0.15": (0.15, 0.0, 0.0),
           "back_0.08": (-0.08, 0.0, 0.0), "side_0.06": (0.0, 0.06, 0.0), "turn_0.3": (0.0, 0.0, 0.3),
           "curve": (0.08, 0.0, 0.2), "diag": (0.06, 0.04, 0.0)}
B0_V_FLOOR, B0_WZ_FLOOR, B0_TOL, B0_TILT = 0.05, 0.2, 0.10, 10.0

# ---------------------------------------------------------------- B2: worse sensors
MOUNT_ERR = dict(pitch_error_deg=4.0, roll_error_deg=1.5, mount_offset=(0.0, 0.0, 0.006))
IMU_2X = {"imu.tilt_bias_deg": 2.0, "imu.gyro_bias_dps": 2.0, "imu.accel_bias": 2.0}
DEPTH_2X = {"depth.sigma_k": 2.0, "depth.dropout": 2.0}
CONTACT_SLOW = {"foot.pressure_odr_hz": 1 / 1.5}
B2_VARIANTS = {   # name: mapper kwargs, params.yaml sensors scale factors
    "nominal": ({}, {}),
    "mount": (MOUNT_ERR, {}),
    "mount_calib": ({**MOUNT_ERR, "calibrate": True}, {}),
    "imu_2x": ({}, IMU_2X),
    "depth_2x": ({}, DEPTH_2X),
    "contact_slow": ({}, CONTACT_SLOW),
    "camera_3hz": ({"hz": 3.0}, {}),
    "camera_late": ({"latency": 0.12}, {}),          # frames 120 ms old (nominal 60), timestamped
    "unstamped": ({"stamped": False}, {}),           # frames mapped with the pose at arrival
    "all_calib": ({**MOUNT_ERR, "calibrate": True, "hz": 3.0}, {**IMU_2X, **DEPTH_2X, **CONTACT_SLOW}),
}
B2_NO_TARGET = ("mount",)

# ---------------------------------------------------------------- B3: model variants
B3_PAYLOAD = round(0.2 * 5.26, 2)       # kg: +20% of the all-up mass in the model
B3_VARIANTS = {   # name: Scene fields, plan link latency
    "nominal": ({}, None),
    **{f"kp{kp:g}_d{dm:g}": ({"kp": kp, "damping": dm}, None)
       for kp, dm in product((10.0, 20.0, 40.0), (0.3, 0.4, 0.55)) if (kp, dm) != (20.0, 0.4)},
    "payload_20": ({"extra_mass": B3_PAYLOAD}, None),
    "friction_0.5": ({"friction": 0.5}, None),
    "friction_0.7": ({"friction": 0.7}, None),
    "latency_100ms": ({}, 0.1),
    # servo chain (sim/servo.py): firmware bus rate + servo delay, gear play, gear friction
    "delay_10ms": ({"servo_delay": 0.010}, None),
    "delay_30ms": ({"servo_delay": 0.030}, None),
    "backlash_1deg": ({"backlash_deg": 1.0}, None),
    "joint_friction_0.08": ({"joint_friction": 0.08}, None),
}

# ---------------------------------------------------------------- tier definitions
TIERS = {
    "B0": dict(smoke=dict(controllers=("contact",), cmds=tuple(B0_CMDS), seeds=(0,)),
               full=dict(controllers=("blind", "contact"), cmds=tuple(B0_CMDS), seeds=(0, 1, 2))),
    "B1": dict(smoke=dict(controllers=("contact", "planned", "ekf"), worlds=WORLDS, speeds=(0.1,), seeds=(0,)),
               full=dict(controllers=("blind", "contact", "planned", "camera", "ekf"), worlds=WORLDS,
                         speeds=(0.05, 0.1, 0.15))),
    "B2": dict(smoke=dict(controllers=("ekf",), worlds=("stones_hard", "stairs"),
                          variants=("nominal", "mount_calib", "all_calib"), seeds=(0,)),
               full=dict(controllers=("ekf",), worlds=("stones", "stones_hard", "stairs", "rubble"),
                         variants=tuple(B2_VARIANTS))),
    "B3": dict(smoke=dict(controllers=("planned",), worlds=("stones",),
                          variants=("nominal", "kp10_d0.55", "payload_20", "friction_0.5"), seeds=(0,)),
               full=dict(controllers=("planned", "ekf"), worlds=("stones", "stairs", "rubble"),
                         variants=tuple(B3_VARIANTS))),
}
B1_TARGETS = ("planned", "camera", "odom_imu", "ekf")
SPEED = 0.1                              # B2, B3


@dataclass(frozen=True)
class Job:
    tier: str
    scene: Scene
    controller: str
    cmd: tuple
    variant: str = "nominal"            # B0: command name; B2/B3: variant name


def jobs_for(tier: str, size: str, split: str = "test", controllers=None) -> list[Job]:
    s = TIERS[tier][size]
    seeds = s.get("seeds", SPLITS[split])
    ctls = controllers or s["controllers"]
    if tier == "B0":
        return [Job(tier, Scene(seed=k), c, B0_CMDS[n], n) for c, n, k in product(ctls, s["cmds"], seeds)]
    if tier == "B1":
        return [Job(tier, Scene(world=w, seed=k), c, (v, 0.0, 0.0))
                for c, w, v, k in product(ctls, s["worlds"], s["speeds"], seeds)]
    out = []
    for c, w, n, k in product(ctls, s["worlds"], s["variants"], seeds):
        scene = Scene(world=w, seed=k)
        if tier == "B3":
            scene = scene.with_(**B3_VARIANTS[n][0])
        out.append(Job(tier, scene, c, (SPEED, 0.0, 0.0), n))
    return out


def scaled_params(scale: dict) -> dict:
    """params.yaml with sensors.<group>.<key> multiplied by the given factors."""
    p = copy.deepcopy(P)
    for path, f in scale.items():
        group, key = path.split(".")
        p["sensors"][group][key] = float(p["sensors"][group][key]) * f
    return p


def make_policy(job: Job):
    if job.controller == "blind":
        return teleop_policy(TeleopController(), job.cmd)
    plan = PLAN_MODES[job.controller]
    mapper_kw, sens_scale, latency = {}, {}, LINK_LATENCY
    if job.tier == "B2":
        mapper_kw, sens_scale = B2_VARIANTS[job.variant]
    if job.tier == "B3" and B3_VARIANTS[job.variant][1] is not None:
        latency = B3_VARIANTS[job.variant][1]
    m = model(job.scene)
    sensors = None
    mapper_kw = dict(mapper_kw)
    if sens_scale:
        p = scaled_params(sens_scale)
        sensors = Sensors(m, params=p, seed=job.scene.seed, imu=plan in ("odom_imu", "ekf"))
        if plan in CAMERA:
            mapper_kw["noise_params"] = p
    pol = foothold_policy(job.scene, job.cmd, plan=plan, seed=job.scene.seed, sensors=sensors,
                          mapper_kw=mapper_kw or None, latency=latency, probes=job.tier == "B2")
    ex, land = pol.executor, []
    latch = ex._latch

    def landing(leg, z, miss=False):               # planned footholds: where they landed vs the plan
        if leg.src is not None and not miss:
            land.append(z - leg.p1[2])
        return latch(leg, z, miss)
    ex._latch = landing
    pol.landings = land
    return pol


def evaluate(job: Job) -> dict:
    m = model(job.scene)
    pol = make_policy(job)
    track, perr = [], []

    def policy(t, d):
        q = pol(t, d)
        track.append((t, d.qpos[0], d.qpos[1], rpy(d)[2]))
        st = getattr(pol, "state", None)
        if st is not None and st.get("pose") is not None:
            e = st["pose"].t - d.qpos[:3]
            perr.append((np.hypot(e[0], e[1]), e[2],
                         np.angle(np.exp(1j * (st["pose"].rpy[2] - rpy(d)[2])))))
        return q

    probes = [Tilt(), Torque(TORQUE_LIMIT), Margin()]
    if job.tier == "B0":
        res = rollout(m, policy, B0_T, settle=0.0, probes=probes, fall_z=None)
        row = _tracking(job, np.array(track), res)
    else:
        feats = features(job.scene)
        goal = max([f.pos[0] + max(f.size[:2]) for f in feats] + [1.0]) + PAST
        tipped, wide = [], [0.0]

        def until(d):
            wide[0] = max(wide[0], abs(d.qpos[1]))
            if tilt_deg(d) > TIP_DEG:
                tipped.append(True)
                return True
            return d.qpos[0] >= goal
        res = rollout(m, policy, 3 * goal / job.cmd[0], settle=0.0, probes=probes, fall_z=None, until=until)
        x = float(res["x"])
        row = {"outcome": "fell" if tipped else "off_course" if wide[0] > OFF_COURSE else
               "crossed" if x >= goal else "stuck",
               "x": round(x, 3), "goal": round(goal, 3), "drift": round(wide[0], 3),
               "t": round(res["t"], 2), "v_avg": round(x / res["t"], 4)}
    row = {"tier": job.tier, "controller": job.controller, "world": job.scene.world, "seed": job.scene.seed,
           "variant": job.variant, "vx": job.cmd[0], "vy": job.cmd[1], "wz": job.cmd[2], **row,
           "max_tilt": round(res["tilt"], 1), "margin_p5": round(res["margin_p5"], 4), "sat": round(res["sat"], 4)}
    ex = getattr(pol, "executor", None)
    if ex is not None:
        row.update({k: ex.counts.get(k, 0) for k in ("planned", "misses", "ik_misses", "held")})
    if perr:
        e = np.array(perr)
        row.update(pose_xy_max=round(1e3 * e[:, 0].max(), 1), pose_xy_end=round(1e3 * e[-1, 0], 1),
                   pose_z_max=round(1e3 * np.abs(e[:, 1]).max(), 1),
                   pose_yaw_max=round(float(np.rad2deg(np.abs(e[:, 2]).max())), 2))
    land = getattr(pol, "landings", [])
    if land:
        row.update(land_n=len(land), land_mean=round(1e3 * float(np.mean(land)), 2),
                   land_abs=round(1e3 * float(np.mean(np.abs(land))), 2))
    st = getattr(pol, "state", {})
    if st.get("probe_resid"):
        r = np.array([e[2] for e in st["probe_resid"]])
        row.update(map_foot_n=len(r), map_foot_mean=round(1e3 * r.mean(), 2), map_foot_sd=round(1e3 * r.std(), 2))
    if isinstance(st.get("calib"), str):
        row["calib"] = "failed"
    elif st.get("calib") is not None:
        row["calib"] = round(st["calib"].angle_deg, 2)
    return row


def _tracking(job: Job, tr: np.ndarray, res: dict) -> dict:
    """Body-frame speed and yaw rate over B0_FROM..end vs the command."""
    tr = tr[tr[:, 0] >= B0_FROM]
    yaw = np.unwrap(tr[:, 3])
    dxy = np.diff(tr[:, 1:3], axis=0)
    mid = 0.5 * (yaw[1:] + yaw[:-1])
    c, s = np.cos(mid), np.sin(mid)
    body = np.stack([c * dxy[:, 0] + s * dxy[:, 1], -s * dxy[:, 0] + c * dxy[:, 1]], axis=1).sum(axis=0)
    dt = tr[-1, 0] - tr[0, 0]
    v, wz = body / dt, (yaw[-1] - yaw[0]) / dt
    vc, wc = np.array(job.cmd[:2]), job.cmd[2]
    v_err = float(np.linalg.norm(v - vc) / max(np.linalg.norm(vc), B0_V_FLOOR))
    wz_err = float(abs(wz - wc) / max(abs(wc), B0_WZ_FLOOR))
    ok = v_err <= B0_TOL and wz_err <= B0_TOL and res["tilt"] < B0_TILT
    return {"outcome": "tracked" if ok else "off", "vx_body": round(v[0], 4), "vy_body": round(v[1], 4),
            "wz_body": round(wz, 4), "v_err": round(v_err, 3), "wz_err": round(wz_err, 3)}


# ---------------------------------------------------------------- summary against the targets
def target(tier: str, controller: str, vx: float, variant: str) -> float | None:
    if tier == "B0":
        return 1.0
    if tier == "B1":
        return None if controller not in B1_TARGETS else 1.0 if vx <= 0.1 + 1e-9 else 0.95
    if tier == "B2":
        return None if variant in B2_NO_TARGET else 0.95
    return 0.90


def _num(rs, k, f):
    v = [float(r[k]) for r in rs if r.get(k) not in (None, "")]
    return f(v) if v else float("nan")


def summarise(tier: str, rows: list[dict]) -> list[dict]:
    """One line per group: success rate against the target, with the worst cases named."""
    key = {"B0": ("controller", "variant"), "B1": ("controller", "vx"),
           "B2": ("controller", "variant"), "B3": ("controller", "variant")}[tier]
    good = "tracked" if tier == "B0" else "crossed"
    groups = defaultdict(list)
    for r in rows:
        groups[tuple(r[k] for k in key)].append(r)
    out = []
    for g, rs in groups.items():
        n = sum(r["outcome"] == good for r in rs)
        tgt = target(tier, rs[0]["controller"], float(rs[0]["vx"]), rs[0]["variant"])
        fails = [f"{r['world']}/{r['seed']}:{r['outcome']}" if tier != "B0" else f"s{r['seed']}" for r in rs
                 if r["outcome"] != good]
        line = {**dict(zip(key, g)), "ok": n, "n": len(rs), "rate": n / len(rs), "target": tgt,
                "pass": None if tgt is None else n / len(rs) >= tgt - 1e-9,
                "tilt_max": _num(rs, "max_tilt", max), "margin_p5_min": _num(rs, "margin_p5", min),
                "sat_mean": _num(rs, "sat", np.mean), "fails": " ".join(fails[:8]) + (" ..." if len(fails) > 8 else "")}
        if tier == "B0":
            line.update(v_err_max=_num(rs, "v_err", max), wz_err_max=_num(rs, "wz_err", max),
                        held_mean=_num(rs, "held", np.mean), ik_mean=_num(rs, "ik_misses", np.mean))
        else:
            line.update(pose_xy_max=_num(rs, "pose_xy_max", max), land_abs=_num(rs, "land_abs", np.mean),
                        map_foot=_num(rs, "map_foot_mean", np.mean))
        out.append(line)
    return out


def print_summary(tier: str, lines: list[dict]) -> None:
    print(f"\n{tier}  ({'speed, yaw-rate error as a share of the command' if tier == 'B0' else 'crossed'})")
    if tier == "B3":                               # the target is on the worst variant
        by_c = defaultdict(list)
        for ln in lines:
            by_c[ln["controller"]].append(ln)
        for c, ls in by_c.items():
            w = min(ls, key=lambda ln: ln["rate"])
            print(f"  {c}: worst variant {w['variant']} {w['ok']}/{w['n']}  "
                  f"{'PASS' if w['rate'] >= 0.9 - 1e-9 else 'FAIL'} (target >= 90%)")
    for ln in lines:
        mark = "    " if ln["pass"] is None else "pass" if ln["pass"] else "FAIL"
        head = "  ".join(f"{ln[k]!s:>12s}" if k != "controller" else f"{ln[k]:9s}" for k in list(ln)[:2])
        extra = (f"v err {ln['v_err_max']:5.1%}  wz err {ln['wz_err_max']:5.1%}  held {ln['held_mean']:5.0f}  "
                 f"ik {ln['ik_mean']:5.0f}" if tier == "B0" else
                 f"pose xy max {ln['pose_xy_max']:5.0f} mm  landing |err| {ln['land_abs']:4.1f} mm"
                 + (f"  map-foot {ln['map_foot']:+4.1f} mm" if tier == "B2" else ""))
        tgt = "" if ln["target"] is None else f"/{ln['target']:.0%}"
        print(f"  {head}  {ln['ok']:3d}/{ln['n']:<3d} {mark}{tgt:5s} tilt {ln['tilt_max']:4.1f}  "
              f"margin p5 {1e3 * ln['margin_p5_min']:+5.0f} mm  sat {ln['sat_mean']:5.1%}  {extra}  {ln['fails']}")


def out_path(tier: str, size: str, split: str) -> Path:
    if size == "smoke":
        return ROOT / "runs" / f"bench_{tier}_smoke.csv"
    return ROOT / "results" / (f"bench_{tier}.csv" if split == "test" else f"bench_{tier}_dev.csv")


def read_rows(path: Path) -> list[dict]:
    with path.open() as f:
        return list(csv.DictReader(f))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tier", nargs="+", default=["B0"], choices=[*TIERS, "all"])
    ap.add_argument("--size", default="smoke", choices=("smoke", "full"))
    ap.add_argument("--split", default="test", choices=tuple(SPLITS), help="full size: layouts 100..115 or 0..7")
    ap.add_argument("--controllers", nargs="+", choices=CONTROLLERS)
    ap.add_argument("--report", action="store_true", help="summarise the last results file, no runs")
    ap.add_argument("--workers", type=int)
    a = ap.parse_args()
    for tier in (list(TIERS) if "all" in a.tier else a.tier):
        path = out_path(tier, a.size, a.split)
        if a.report:
            rows = read_rows(path)
        else:
            jobs = jobs_for(tier, a.size, a.split, a.controllers)
            print(f"{tier}: {len(jobs)} runs")
            rows = run_many(evaluate, jobs, workers=a.workers, chunksize=1)
            write_rows(path, rows, tier=tier, size=a.size, split=a.split if a.size == "full" else "smoke",
                       controllers=sorted({j.controller for j in jobs}))
        print_summary(tier, summarise(tier, rows))
        if not a.report:
            print(f"wrote {path.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
