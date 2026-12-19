"""Walking-session analysis: timing, servo tracking and contact in a recorded walk.

Works from :class:`data.session_replay.SessionReplay` (raw frames re-decoded through
``hexapod_protocol``), like :mod:`data.session_export`, so it needs no hardware and
reads exactly what the live link saw. Record the walk with the streams it uses::

    hexapod-cli log --streams joint_state,servo_goals,servo_status,contact_state,\
i2c_sensors_raw,health --rate 100 --seconds 60

(the firmware caps each stream at its own maximum: 50 Hz for joint_state,
servo_goals and servo_status, 100 Hz for contact and raw foot sensors, 10 Hz for
health), or use ``tools/analysis/twist_sequence_test.py``, which drives a command
script while recording.

:func:`build_walk_report` covers:

- stream rates and gaps on the robot clock; host-vs-robot clock drift (ppm) and
  USB arrival jitter;
- goal -> measured joint lag (best fit in 10 ms steps) and the remaining RMS
  tracking error per joint role; share of clamped goals;
- contact state share per foot; servo |load| p95 (% of max), peak temperature,
  hardware-error samples; battery start / min / end.

Time series are returned on the robot clock in seconds (``timestamp_ms / 1000``).
numpy only, Qt-free.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from hexapod_protocol import telemetry as tlm

from .session_replay import SessionReplay

NUM_LEGS = 6
NUM_JOINTS = 18
ROLES = ("coxa", "femur", "tibia")
LOAD_PER_PERCENT = 10.0  # present load is ~0.1 % units on both MX-28 tables


@dataclass
class StreamSeries:
    """One stream's frames: robot time (s), host arrival (s), decoded records."""

    t: np.ndarray
    host: np.ndarray
    records: list


@dataclass
class WalkSeries:
    """Arrays extracted once from a session for the walking analyses."""

    streams: dict = field(default_factory=dict)  # name -> StreamSeries
    t_joint: np.ndarray = field(default_factory=lambda: np.zeros(0))
    joints: np.ndarray = field(default_factory=lambda: np.zeros((0, NUM_JOINTS)))
    t_goal: np.ndarray = field(default_factory=lambda: np.zeros(0))
    goals: np.ndarray = field(default_factory=lambda: np.zeros((0, NUM_JOINTS)))
    goal_clamped: np.ndarray = field(
        default_factory=lambda: np.zeros((0, NUM_JOINTS), bool)
    )
    t_contact: np.ndarray = field(default_factory=lambda: np.zeros(0))
    contact: np.ndarray = field(default_factory=lambda: np.zeros((0, NUM_LEGS), int))
    t_servo: np.ndarray = field(default_factory=lambda: np.zeros(0))
    servo: dict = field(
        default_factory=dict
    )  # load %, temperature C, voltage V, error; by servo id
    t_health: np.ndarray = field(default_factory=lambda: np.zeros(0))
    battery_v: np.ndarray = field(default_factory=lambda: np.zeros(0))

    @classmethod
    def from_replay(cls, replay: SessionReplay) -> WalkSeries:
        raw: dict = {}
        for frame in replay.iter_decoded_frames():
            if frame.stream is None or frame.record is None:
                continue
            raw.setdefault(frame.stream, []).append(
                (frame.timestamp_ms / 1000.0, frame.host_time_ns / 1e9, frame.record)
            )
        out = cls()
        for name, rows in raw.items():
            rows.sort(key=lambda r: r[0])
            out.streams[name] = StreamSeries(
                np.array([r[0] for r in rows]),
                np.array([r[1] for r in rows]),
                [r[2] for r in rows],
            )
        out._fill()
        return out

    def stream(self, name: str) -> StreamSeries | None:
        return self.streams.get(name)

    def _fill(self) -> None:
        js = self.stream("joint_state")
        if js is not None:
            self.t_joint = js.t
            self.joints = _angles(js.records, "joints")
        sg = self.stream("servo_goals")
        if sg is not None:
            self.t_goal = sg.t
            self.goals = _angles(sg.records, "goals")
            self.goal_clamped = np.zeros(self.goals.shape, bool)
            for k, rec in enumerate(sg.records):
                for g in rec.goals:
                    if 0 <= g.leg < NUM_LEGS and 0 <= g.joint < 3:
                        self.goal_clamped[k, 3 * g.leg + g.joint] = g.clamped
        cs = self.stream("contact_state")
        if cs is not None:
            self.t_contact = cs.t
            self.contact = np.full((len(cs.t), NUM_LEGS), 5, int)  # STALE when missing
            for k, rec in enumerate(cs.records):
                for i, foot in enumerate(rec.feet[:NUM_LEGS]):
                    self.contact[k, i] = foot.state
        ss = self.stream("servo_status")
        if ss is not None:
            self.t_servo = ss.t
            ids = sorted({s.id for rec in ss.records for s in rec.servos})
            col = {sid: c for c, sid in enumerate(ids)}
            n = len(ss.t)
            arr = {
                k: np.full((n, len(ids)), np.nan)
                for k in ("load", "temperature", "voltage", "error")
            }
            for k, rec in enumerate(ss.records):
                for s in rec.servos:
                    c = col[s.id]
                    arr["load"][k, c] = s.load / LOAD_PER_PERCENT
                    arr["temperature"][k, c] = s.temperature_c
                    arr["voltage"][k, c] = s.voltage_mv / 1000.0
                    arr["error"][k, c] = s.hardware_error
            self.servo = {"ids": ids, **arr}
        hs = self.stream("health")
        if hs is not None:
            self.t_health = hs.t
            self.battery_v = np.array([rec.battery_mv / 1000.0 for rec in hs.records])


def _angles(records: list, attr: str) -> np.ndarray:
    """(N, 18) joint angles (rad), leg-major coxa/femur/tibia; NaN where absent."""
    q = np.full((len(records), NUM_JOINTS), np.nan)
    for k, rec in enumerate(records):
        for a in getattr(rec, attr):
            if 0 <= a.leg < NUM_LEGS and 0 <= a.joint < 3:
                q[k, 3 * a.leg + a.joint] = np.radians(a.angle_centideg / 100.0)
    return q


def hold(t_src: np.ndarray, values: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Latest sample of ``values`` at or before each ``t`` (NaN before the first)."""
    k = np.searchsorted(t_src, t, side="right") - 1
    out = np.asarray(values, dtype=float)[np.clip(k, 0, None)].copy()
    out[k < 0] = np.nan
    return out


def interp(t_src: np.ndarray, values: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Per-column linear interpolation of (N, M) ``values``; NaN outside ``t_src``."""
    values = np.asarray(values, dtype=float)
    out = np.full((len(t), values.shape[1]), np.nan)
    inside = (t >= t_src[0]) & (t <= t_src[-1])
    for c in range(values.shape[1]):
        ok = np.isfinite(values[:, c])
        if ok.sum() >= 2:
            out[inside, c] = np.interp(t[inside], t_src[ok], values[ok, c])
    return out


def tracking_lag(series: WalkSeries, max_lag_s: float = 0.2) -> dict | None:
    """Goal -> measured joint lag (s) with the lowest RMS error, in 5 ms steps.

    Goals are interpolated between their samples (holding them would make every
    lag within one 20 ms sample fit equally well). Returns ``{"lag_s", "rms_deg",
    "per_role_rms_deg", "error"}`` or None when either stream is missing. The fit
    is a pure delay: a servo that also lags in amplitude shows it as remaining RMS
    error.
    """
    if len(series.t_joint) < 10 or len(series.t_goal) < 10:
        return None
    best = None
    for lag in np.arange(0.0, max_lag_s + 1e-9, 0.005):
        err = series.joints - interp(series.t_goal, series.goals, series.t_joint - lag)
        rms = float(np.sqrt(np.nanmean(err**2)))
        if best is None or rms < best[1]:
            best = (float(lag), rms, err)
    lag, rms, err = best
    return {
        "lag_s": lag,
        "rms_deg": float(np.degrees(rms)),
        "per_role_rms_deg": {
            role: float(np.degrees(np.sqrt(np.nanmean(err[:, j::3] ** 2))))
            for j, role in enumerate(ROLES)
        },
        "error": err,
    }


def motion_onset(
    series: WalkSeries, last: bool = False, thr_deg: float = 0.5
) -> float | None:
    """Robot time (s) a leg first (``last``: finally) moves more than ``thr_deg``
    from where it rests at the start (end) of the log: the midpoint between the last
    still and first moving joint_state sample (+-10 ms at 50 Hz). The log side of a
    video sync."""
    t, q = series.t_joint, series.joints
    if len(t) < 2:
        return None
    ref = q[-1] if last else q[0]
    moved = np.flatnonzero(np.nanmax(np.abs(q - ref), axis=1) > np.radians(thr_deg))
    if not len(moved):
        return None
    if last:
        k = moved[-1]
        return float(0.5 * (t[k] + t[min(k + 1, len(t) - 1)]))
    k = moved[0]
    return float(0.5 * (t[max(k - 1, 0)] + t[k]))


def stream_timing(series: WalkSeries) -> dict:
    """Per stream: count, rate, median/max interval, gaps > 3x median, clock drift
    (host vs robot, ppm) and arrival jitter (ms, after removing the drift)."""
    out: dict = {}
    for name, s in sorted(series.streams.items()):
        n = len(s.t)
        e: dict = {"n": n}
        if n > 1 and s.t[-1] > s.t[0]:
            dt = np.diff(s.t)
            med = float(np.median(dt))
            e.update(
                hz=(n - 1) / (s.t[-1] - s.t[0]),
                dt_median_ms=1e3 * med,
                gap_max_ms=1e3 * float(dt.max()),
                gaps=int(np.sum(dt > 3 * med)) if med > 0 else 0,
            )
        if n > 10:
            rel = s.t - s.t[0]
            offset = s.host - s.t
            offset = offset - np.median(offset)
            fit = np.polyfit(rel, offset, 1)
            e["clock_ppm"] = 1e6 * float(fit[0])
            e["jitter_ms"] = 1e3 * float(np.std(offset - np.polyval(fit, rel)))
        out[name] = e
    return out


def clock_fit(series: WalkSeries) -> dict | None:
    """Host vs robot clock over every frame: drift (ppm), median arrival delay
    above the earliest frame (ms) and jitter (ms) after removing the drift."""
    t = (
        np.concatenate([s.t for s in series.streams.values()])
        if series.streams
        else np.zeros(0)
    )
    if len(t) < 20 or t.max() <= t.min():
        return None
    host = np.concatenate([s.host for s in series.streams.values()])
    rel = t - t.min()
    offset = host - t
    offset = offset - np.median(offset)  # host epoch ~1.7e9 s: centre before fitting
    fit = np.polyfit(rel, offset, 1)
    resid = offset - np.polyval(fit, rel)
    return {
        "drift_ppm": 1e6 * float(fit[0]),
        "jitter_ms": 1e3 * float(np.std(resid)),
        "arrival_spread_ms": 1e3
        * float(np.percentile(resid, 99) - np.percentile(resid, 1)),
    }


def contact_shares(series: WalkSeries) -> dict:
    """``{state_name: [share per foot]}`` for every state seen."""
    if not len(series.t_contact):
        return {}
    out = {}
    for state, name in sorted(tlm.CONTACT_STATE_NAMES.items()):
        if (series.contact == state).any():
            out[name] = [
                round(float(np.mean(series.contact[:, i] == state)), 3)
                for i in range(NUM_LEGS)
            ]
    return out


def build_walk_report(replay: SessionReplay, series: WalkSeries | None = None) -> dict:
    """JSON-compatible walking report (see the module docstring)."""
    series = series or WalkSeries.from_replay(replay)
    rep: dict = {
        "session_id": replay.meta.get("session_id", replay.dir.name),
        "streams": stream_timing(series),
    }
    clock = clock_fit(series)
    if clock is not None:
        rep["clock"] = clock
    if len(series.t_goal):
        rep["goals_clamped_share"] = round(float(series.goal_clamped.mean()), 4)
    lag = tracking_lag(series)
    if lag is not None:
        rep["tracking"] = {k: v for k, v in lag.items() if k != "error"}
    onset, end = motion_onset(series), motion_onset(series, last=True)
    if onset is not None:
        rep["motion"] = {"first_s": onset, "last_s": end}
    shares = contact_shares(series)
    if shares:
        rep["contact_share"] = shares
    sv = series.servo
    if sv and len(series.t_servo):
        load = np.abs(sv["load"])
        rep["servo"] = {
            "load_p95_percent": _nan_stat(np.nanpercentile, load, 95),
            "load_max_percent": _nan_stat(np.nanmax, load),
            "temperature_max_c": _nan_stat(np.nanmax, sv["temperature"]),
            "error_samples": int(np.nansum(sv["error"] > 0)),
        }
        if np.isfinite(load).any():
            p95 = np.nanpercentile(load, 95, axis=0)
            worst = int(np.nanargmax(p95))
            rep["servo"]["worst_id"] = int(sv["ids"][worst])
            rep["servo"]["worst_load_p95_percent"] = float(p95[worst])
    if len(series.t_health):
        b = series.battery_v
        rep["battery_v"] = {
            "start": float(b[0]),
            "min": float(np.min(b)),
            "end": float(b[-1]),
        }
    return rep


def _nan_stat(fn, values: np.ndarray, *args) -> float | None:
    return float(fn(values, *args)) if np.isfinite(values).any() else None


def render_walk_report(rep: dict) -> str:
    """Format :func:`build_walk_report` output as text."""
    lines = [f"Walk report: {rep.get('session_id', 'unknown')}", ""]
    lines.append(
        f"{'stream':18s} {'n':>7s} {'Hz':>6s} {'dt med':>8s} {'gap max':>8s} "
        f"{'gaps':>5s} "
        f"{'clock ppm':>10s} {'jitter':>8s}"
    )
    for name, e in rep["streams"].items():
        lines.append(
            f"{name:18s} {e['n']:7d} {e.get('hz', float('nan')):6.1f} "
            f"{e.get('dt_median_ms', float('nan')):6.1f}ms "
            f"{e.get('gap_max_ms', float('nan')):6.1f}ms "
            f"{e.get('gaps', 0):5d} {e.get('clock_ppm', float('nan')):10.0f} "
            f"{e.get('jitter_ms', float('nan')):6.1f}ms"
        )
    if "clock" in rep:
        c = rep["clock"]
        lines.append(
            f"host vs robot clock: drift {c['drift_ppm']:.0f} ppm, arrival jitter "
            f"{c['jitter_ms']:.1f} ms (1-99% spread {c['arrival_spread_ms']:.1f} ms)"
        )
    if "motion" in rep:
        m = rep["motion"]
        lines.append(
            f"\nlegs move from {m['first_s']:.3f} s to {m['last_s']:.3f} s "
            "(robot clock)"
        )
    if "tracking" in rep:
        tr = rep["tracking"]
        roles = ", ".join(f"{k} {v:.2f}" for k, v in tr["per_role_rms_deg"].items())
        lines.append(
            f"joints follow goals {1e3 * tr['lag_s']:.0f} ms late (best fit); "
            f"remaining rms {tr['rms_deg']:.2f} deg ({roles})"
        )
    if "goals_clamped_share" in rep:
        lines.append(
            f"clamped goals: {100 * rep['goals_clamped_share']:.2f}% of joint samples"
        )
    if "contact_share" in rep:
        lines.append("\ncontact state share per foot (legs 1..6):")
        for name, shares in rep["contact_share"].items():
            lines.append(f"  {name:8s} {shares}")
    if "servo" in rep:
        s = rep["servo"]
        lines.append(
            f"\nservos: |load| p95 {_fmt(s['load_p95_percent'])}% "
            f"max {_fmt(s['load_max_percent'])}%"
            + (
                f" (worst id {s['worst_id']}: p95 {s['worst_load_p95_percent']:.0f}%)"
                if "worst_id" in s
                else ""
            )
            + f", max temperature {_fmt(s['temperature_max_c'])} C, "
            f"error samples {s['error_samples']}"
        )
    if "battery_v" in rep:
        b = rep["battery_v"]
        lines.append(
            f"battery: {b['start']:.2f} V start, {b['min']:.2f} V min, "
            f"{b['end']:.2f} V end"
        )
    return "\n".join(lines) + "\n"


def _fmt(v: float | None) -> str:
    return "n/a" if v is None else f"{v:.0f}"
