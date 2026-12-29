"""Robot session logs (`hexapod-cli log`) -> our telemetry CSV, plus a health check.

    uv run python tools/robot_log.py SESSION_DIR                 # check: rates, clocks, tracking
    uv run python tools/robot_log.py SESSION_DIR --csv out.csv   # also write our telemetry CSV

`hexapod-cli log --streams ...` records a session folder: session.json (manifest),
raw_frames.bin (wire frames), telemetry.jsonl (one decoded record per line:
{"host_time_ns", "robot_time_ms", "stream", "data"}) and events.jsonl (operator marks). We
read telemetry.jsonl and events.jsonl as plain JSON; nothing from the companion is imported.
The companion's own reports are `hexapod-cli analyze walk|odometry|contact-timing`; this one
adds our telemetry CSV and feeds analysis/robot_replay.py.

Conventions (checked against their firmware, commit in params.yaml):
  - joint_state / servo_goals: (leg 0..5, joint 0..2 = coxa/femur/tibia, centidegrees),
    angles from the centred-servo pose. Their leg IK (gait/leg_ik.cpp) and our leg_fk agree
    on every sign (random poses: 0.007 deg), so q_ours = angle, leg index = ours.
  - servo_status: per servo id, position in 4096 ticks, load +-1000 = +-100% of max torque
    (MX-28 Protocol 2.0 Present Load). Default servo map: id = 3 * leg + joint + 1, sign +1,
    trim 0 (their applyRobotMotionProfile); pass another map if the robot's config differs.
  - servo_goals: the firmware sends an empty frame when its goal lock is busy; goals() drops
    those, so the last full goal holds.
  - leg_state is not used: it only carries maintenance SET_LEG_TARGET attempts and is empty
    while walking. Commanded feet come from servo_goals through leg_fk (goal_feet()).
  - contact_state: firmware states 0..6 = AIR NEAR TOUCH LOADED RELEASE STALE FAULT
    (hexapod/contact.py has the same numbers).
Time is the robot clock (robot_time_ms) unless stated; host_time_ns is kept for syncing
with things the laptop sees.
"""
from __future__ import annotations

import csv
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.contact import Contact  # noqa: E402
from hexapod.kinematics import Geometry, leg_fk, leg_to_body  # noqa: E402
from hexapod.telemetry import columns  # noqa: E402

N_LEGS, N_JOINTS = 6, 18
TICK_RAD = 2 * np.pi / 4096
CENTRE = 2048
LOAD_FULL = 1000.0


def default_servo_map() -> dict[int, tuple[int, int, int, int]]:
    """servo id -> (leg, joint, sign, trim_ticks): the firmware's default map."""
    return {3 * leg + j + 1: (leg, j, 1, 0) for leg in range(N_LEGS) for j in range(3)}


@dataclass
class Session:
    path: Path
    meta: dict
    records: dict[str, list[tuple[float, float, dict]]]   # stream -> [(t_robot s, t_host s, data)]
    events: list[dict] = field(default_factory=list)

    def stream(self, name: str) -> list[tuple[float, float, dict]]:
        return self.records.get(name, [])


def load(path: Path) -> Session:
    """Read a session folder (or a telemetry.jsonl file directly)."""
    path = Path(path)
    tl = path if path.suffix == ".jsonl" else path / "telemetry.jsonl"
    folder = tl.parent
    recs: dict[str, list] = {}
    with tl.open() as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            r = json.loads(line)
            recs.setdefault(r["stream"], []).append(
                (r["robot_time_ms"] / 1000.0, r["host_time_ns"] / 1e9, r["data"]))
    for v in recs.values():
        v.sort(key=lambda e: e[0])
    meta = json.loads((folder / "session.json").read_text()) if (folder / "session.json").exists() else {}
    events = []
    if (folder / "events.jsonl").exists():
        events = [json.loads(s) for s in (folder / "events.jsonl").read_text().splitlines() if s.strip()]
    return Session(folder, meta, recs, events)


# ---------------------------------------------------------------- streams as arrays
def _angles(sess: Session, stream: str, key: str) -> tuple[np.ndarray, np.ndarray]:
    rows = sess.stream(stream)
    t = np.array([r[0] for r in rows])
    Q = np.full((len(rows), N_JOINTS), np.nan)
    for k, (_, _, d) in enumerate(rows):
        for e in d.get(key, []):
            if 0 <= e["leg"] < N_LEGS and 0 <= e["joint"] < 3:
                Q[k, 3 * e["leg"] + e["joint"]] = np.deg2rad(e["angle_centideg"] / 100.0)
    return t, Q


def joints(sess: Session) -> tuple[np.ndarray, np.ndarray]:
    """Measured joint angles: t (N,), q (N, 18) rad, our order (leg-major coxa/femur/knee)."""
    return _angles(sess, "joint_state", "joints")


def goals(sess: Session) -> tuple[np.ndarray, np.ndarray]:
    """Commanded joint angles after IK and clamping (servo_goals), empty frames dropped."""
    t, q = _angles(sess, "servo_goals", "goals")
    full = np.isfinite(q).all(axis=1)
    return t[full], q[full]


def goal_feet(sess: Session, g: Geometry) -> tuple[np.ndarray, np.ndarray]:
    """Commanded foot positions (servo_goals through leg_fk) in our body frame: t, (N, 6, 3) m."""
    t, q = goals(sess)
    F = np.array([[leg_to_body(g, i, leg_fk(g, qk[3 * i:3 * i + 3])) for i in range(N_LEGS)] for qk in q])
    return t, F.reshape(-1, N_LEGS, 3)


def contacts(sess: Session) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Firmware contact states: t, state (N, 6) int, pressure_delta (N, 6)."""
    rows = sess.stream("contact_state")
    t = np.array([r[0] for r in rows])
    S = np.full((len(rows), N_LEGS), int(Contact.STALE))
    D = np.zeros((len(rows), N_LEGS))
    for k, (_, _, d) in enumerate(rows):
        for i, ft in enumerate(d.get("feet", [])[:N_LEGS]):
            S[k, i], D[k, i] = ft["state"], ft.get("pressure_delta", 0)
    return t, S, D


def raw_feet(sess: Session) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Raw foot sensors (i2c_sensors_raw): t, proximity (N, 6), pressure (N, 6) counts."""
    rows = sess.stream("i2c_sensors_raw")
    t = np.array([r[0] for r in rows])
    P = np.zeros((len(rows), N_LEGS))
    R = np.zeros((len(rows), N_LEGS))
    for k, (_, _, d) in enumerate(rows):
        for i, ft in enumerate(d.get("feet", [])[:N_LEGS]):
            P[k, i], R[k, i] = ft["proximity"], ft["pressure_raw"]
    return t, P, R


def servos(sess: Session, smap: dict | None = None) -> dict[str, np.ndarray]:
    """servo_status: t, position (rad, our joint order), load (fraction of max torque),
    temperature (C), voltage (V), hardware_error; (N, 18) each, NaN where not reported."""
    smap = smap or default_servo_map()
    rows = sess.stream("servo_status")
    n = len(rows)
    out = {k: np.full((n, N_JOINTS), np.nan) for k in ("position", "load", "temperature", "voltage", "error")}
    out["t"] = np.array([r[0] for r in rows])
    for k, (_, _, d) in enumerate(rows):
        for s in d.get("servos", []):
            if s["id"] not in smap:
                continue
            leg, j, sign, trim = smap[s["id"]]
            c = 3 * leg + j
            out["position"][k, c] = sign * (s["position"] - CENTRE - trim) * TICK_RAD
            out["load"][k, c] = s["load"] / LOAD_FULL
            out["temperature"][k, c] = s["temperature_c"]
            out["voltage"][k, c] = s["voltage_mv"] / 1000.0
            out["error"][k, c] = s["hardware_error"]
    return out


def battery(sess: Session) -> tuple[np.ndarray, np.ndarray]:
    rows = sess.stream("health")
    return np.array([r[0] for r in rows]), np.array([r[2].get("battery_mv", np.nan) / 1000.0 for r in rows])


def hold(t_src: np.ndarray, X: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Latest sample of X at or before each t (NaN before the first)."""
    k = np.searchsorted(t_src, t, side="right") - 1
    out = X[np.clip(k, 0, None)].astype(float)
    out[k < 0] = np.nan
    return out


def motion_onset(t: np.ndarray, q: np.ndarray, thr_deg: float = 0.5, last: bool = False) -> float:
    """First (or, last=True, final) time a joint moves more than thr from where it rests
    at the start (end) of the log: the log side of a video sync."""
    ref = q[-1] if last else q[0]
    moved = np.nanmax(np.abs(q - ref), axis=1) > np.deg2rad(thr_deg)
    idx = np.flatnonzero(moved)
    if not len(idx):
        return float("nan")
    return float(t[idx[-1]] if last else t[idx[0]])


def tracking_lag(sess: Session, max_lag: float = 0.2) -> tuple[float, float, np.ndarray]:
    """Goal -> measured joint lag that fits best (10 ms steps): (lag s, rms rad, error)."""
    t, q = joints(sess)
    tg, qg = goals(sess)
    best = None
    for lag in np.arange(0.0, max_lag + 1e-9, 0.01):
        err = q - hold(tg, qg, t - lag)
        rms = float(np.sqrt(np.nanmean(err ** 2)))
        if best is None or rms < best[1]:
            best = (float(lag), rms, err)
    return best


# ---------------------------------------------------------------- telemetry CSV
def to_telemetry(sess: Session, out: Path, torque_limit: float | None = None) -> int:
    """Our telemetry CSV (hexapod/telemetry.py) at the joint_state rate: q measured, cmd =
    latest servo goal, tau = latest servo load x stall torque, contact = TOUCH or LOADED.
    Body pose columns stay empty (no IMU stream)."""
    if torque_limit is None:
        torque_limit = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())["servo"]["torque_limit"]
    t, q = joints(sess)
    tg, qg = goals(sess)
    sv = servos(sess)
    tc, S, _ = contacts(sess)
    cmd = hold(tg, qg, t) if len(tg) else np.full_like(q, np.nan)
    tau = np.full_like(q, np.nan)
    if len(sv["t"]):
        L = sv["load"].copy()          # a servo missing from a frame keeps its last value
        for c in range(N_JOINTS):
            ok = ~np.isnan(L[:, c])
            if ok.any():
                tau[:, c] = hold(sv["t"][ok], L[ok, c], t) * torque_limit
    con = np.full((len(t), N_LEGS), np.nan)
    if len(tc):
        st = hold(tc, S.astype(float), t)
        con = np.where(np.isnan(st), np.nan, np.isin(st, (Contact.TOUCH, Contact.LOADED)).astype(float))
    cols = columns(N_LEGS)
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fmt = lambda v: "" if not np.isfinite(v) else f"{v:.6g}"   # noqa: E731
    with out.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for k in range(len(t)):
            tmax = np.nanmax(np.abs(tau[k])) if np.isfinite(tau[k]).any() else np.nan
            row = [t[k] - t[0], *[np.nan] * 10, *q[k], *cmd[k], *tau[k], *con[k], tmax]
            w.writerow([fmt(float(v)) for v in row])
    return len(t)


# ---------------------------------------------------------------- check
def check(sess: Session) -> dict:
    """What to look at right after a recording: is everything there, at what rate, do the
    clocks agree, do the joints follow the goals."""
    rep: dict = {"streams": {}}
    for name, rows in sorted(sess.records.items()):
        tr = np.array([r[0] for r in rows])
        th = np.array([r[1] for r in rows])
        dt = np.diff(tr) if len(tr) > 1 else np.array([np.nan])
        e = {"n": len(rows), "hz": (len(tr) - 1) / (tr[-1] - tr[0]) if len(tr) > 1 and tr[-1] > tr[0] else np.nan,
             "dt_med_ms": 1e3 * float(np.median(dt)), "gap_max_ms": 1e3 * float(np.max(dt))}
        if len(tr) > 10:                       # host arrival - robot stamp: drift and jitter
            lag = th - tr
            a = np.polyfit(tr - tr[0], lag, 1)
            e["clock_ppm"] = 1e6 * a[0]
            e["arrival_jitter_ms"] = 1e3 * float(np.std(lag - np.polyval(a, tr - tr[0])))
        rep["streams"][name] = e
    t, q = joints(sess)
    tg, qg = goals(sess)
    if len(t) > 10 and len(tg) > 10:
        lag, rms, err = tracking_lag(sess)
        rep["tracking"] = {"lag_ms": 1e3 * lag, "rms_deg": float(np.rad2deg(rms)),
                           "per_joint_rms_deg": {n: float(np.rad2deg(np.sqrt(np.nanmean(err[:, j::3] ** 2))))
                                                 for j, n in enumerate(("coxa", "femur", "knee"))}}
    tc, S, _ = contacts(sess)
    if len(tc):
        rep["contact_share"] = {Contact(s).name: [round(float(np.mean(S[:, i] == s)), 3) for i in range(N_LEGS)]
                                for s in Contact if (S == s).any()}
    sv = servos(sess)
    if len(sv["t"]):
        rep["servo"] = {"temp_max_C": float(np.nanmax(sv["temperature"])) if np.isfinite(sv["temperature"]).any() else None,
                        "load_p95": float(np.nanpercentile(np.abs(sv["load"]), 95)) if np.isfinite(sv["load"]).any() else None,
                        "errors": int(np.nansum(sv["error"] > 0))}
    tb, vb = battery(sess)
    if len(tb):
        rep["battery_V"] = {"start": float(vb[0]), "min": float(np.nanmin(vb)), "end": float(vb[-1])}
    return rep


def print_check(rep: dict) -> None:
    print(f"{'stream':18s} {'n':>7s} {'Hz':>6s} {'dt med':>7s} {'gap max':>8s} {'clock ppm':>10s} {'jitter':>7s}")
    for name, e in rep["streams"].items():
        print(f"{name:18s} {e['n']:7d} {e['hz']:6.1f} {e['dt_med_ms']:6.1f}ms {e['gap_max_ms']:7.1f}ms "
              f"{e.get('clock_ppm', float('nan')):10.0f} {e.get('arrival_jitter_ms', float('nan')):6.1f}ms")
    if "tracking" in rep:
        tr = rep["tracking"]
        pj = ", ".join(f"{k} {v:.2f}" for k, v in tr["per_joint_rms_deg"].items())
        print(f"joints vs goals: best lag {tr['lag_ms']:.0f} ms, rms {tr['rms_deg']:.2f} deg ({pj})")
    if "contact_share" in rep:
        print("contact state share per leg:")
        for k, v in rep["contact_share"].items():
            print(f"  {k:8s} {v}")
    if "servo" in rep:
        print(f"servos: max temp {rep['servo']['temp_max_C']} C, |load| p95 {rep['servo']['load_p95']}, error frames {rep['servo']['errors']}")
    if "battery_V" in rep:
        b = rep["battery_V"]
        print(f"battery: {b['start']:.2f} V start, {b['min']:.2f} min, {b['end']:.2f} end")


def main() -> None:
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("session", type=Path, help="session folder (or its telemetry.jsonl)")
    ap.add_argument("--csv", type=Path, help="write our telemetry CSV here")
    a = ap.parse_args()
    sess = load(a.session)
    print_check(check(sess))
    if a.csv:
        n = to_telemetry(sess, a.csv)
        print(f"wrote {a.csv} ({n} rows)")


if __name__ == "__main__":
    main()
