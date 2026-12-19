"""Foot contact timing: touchdowns and lift-offs read off slow-motion video, against
the firmware's published contact states.

Video events are a CSV with columns ``frame, leg, event``: the first frame where a
foot touches the floor (``down``) or leaves it (``up``); legs 1..6 as the firmware
numbers them. Video frames map to the robot clock through syncs: ``(frame,
robot_s)`` pairs. One sync uses the nominal frame rate; two also fit it. Without a
robot time, the first sync is the first leg motion in the log and a second the
last (:func:`data.walk_analysis.motion_onset`): mark the frame where a leg first
(last) visibly moves.

Per event: delay from the video moment to the first TOUCH-or-LOADED and to the
first LOADED (``down``), or to leaving TOUCH/LOADED (``up``). ``pre`` marks events
whose target state was already held when the search began (a lift too short for
the sensors to see, or a sync that is off). A MuJoCo simulation of the firmware
tripod with nominal thresholds predicts LOADED ~70 ms after touchdown and release
~100 ms after lift-off. numpy only, Qt-free.
"""

from __future__ import annotations

import csv
from collections.abc import Callable
from pathlib import Path

import numpy as np

from .walk_analysis import WalkSeries, motion_onset

PRE_S, WINDOW_S = 0.05, 0.5  # searched before (sync error) and after each event
TOUCH, LOADED = 2, 3
ON = (TOUCH, LOADED)


def read_video_events(path: Path | str) -> list[tuple[int, int, str]]:
    """``[(frame, leg 0..5, "down"|"up")]`` from a frame,leg,event CSV."""
    with Path(path).open(newline="", encoding="utf-8") as f:
        rows = [
            (int(r["frame"]), int(r["leg"]) - 1, r["event"].strip().lower())
            for r in csv.DictReader(f)
        ]
    bad = [r for r in rows if r[2] not in ("down", "up") or not 0 <= r[1] < 6]
    if bad:
        raise ValueError(f"bad video event rows (leg 1..6, event down/up): {bad[:3]}")
    return rows


def frame_clock(syncs: list[tuple[int, float]], fps: float) -> Callable[[float], float]:
    """Video frame -> robot time (s) from one sync (nominal fps) or two (fitted)."""
    if not syncs:
        raise ValueError("need at least one sync")
    if len(syncs) == 1:
        f0, t0 = syncs[0]
        return lambda f: t0 + (f - f0) / fps
    (f0, t0), (f1, t1) = syncs[0], syncs[-1]
    rate = (t1 - t0) / (f1 - f0)
    return lambda f: t0 + (f - f0) * rate


def resolve_syncs(
    series: WalkSeries, syncs: list[tuple[int, float | None]]
) -> list[tuple[int, float]]:
    """Fill missing robot times: first sync = first leg motion, second = last."""
    out = []
    for n, (frame, t) in enumerate(syncs):
        if t is None:
            t = motion_onset(series, last=n > 0)
            if t is None:
                raise ValueError(
                    "no leg motion in joint_state: give the sync's robot time"
                )
        out.append((frame, float(t)))
    return out


def event_delays(
    t_c: np.ndarray, states: np.ndarray, t_event: float, kind: str
) -> dict:
    """Seconds from a video event to the first matching state of one foot."""
    a = np.searchsorted(t_c, t_event - PRE_S)
    b = np.searchsorted(t_c, t_event + WINDOW_S)
    if a >= b:
        return {}
    seg, ts = states[a:b], t_c[a:b]

    def first(mask: np.ndarray) -> tuple[float, bool]:
        if mask[0]:
            return float("nan"), True
        k = np.flatnonzero(mask)
        return (float(ts[k[0]] - t_event), False) if len(k) else (float("nan"), False)

    if kind == "down":
        touch, pre_t = first(np.isin(seg, ON))
        loaded, pre_l = first(seg == LOADED)
        return {"touch": touch, "loaded": loaded, "pre": pre_t or pre_l}
    off, pre = first(~np.isin(seg, ON))
    return {"release": off, "pre": pre}


def analyse_contact_timing(
    series: WalkSeries,
    events: list[tuple[int, int, str]],
    syncs: list[tuple[int, float | None]],
    fps: float = 240.0,
) -> tuple[list[dict], dict]:
    """Per-event rows and a summary (median / p90 / min / max ms, missed, pre)."""
    if not len(series.t_contact):
        raise ValueError("contact timing needs contact_state in the session")
    pairs = resolve_syncs(series, syncs)
    clock = frame_clock(pairs, fps)
    rows = []
    for frame, leg, kind in events:
        t_e = clock(frame)
        d = event_delays(series.t_contact, series.contact[:, leg], t_e, kind)
        if d:
            rows.append(
                {"frame": frame, "leg": leg + 1, "event": kind, "t_s": t_e, **d}
            )
    summary: dict = {
        "syncs": pairs,
        "events": len(rows),
        "pre": sum(r["pre"] for r in rows),
    }
    for key, kind in (("touch", "down"), ("loaded", "down"), ("release", "up")):
        use = [r for r in rows if r["event"] == kind and not r["pre"]]
        vals = np.array([1e3 * r[key] for r in use if np.isfinite(r[key])])
        if len(vals):
            summary[key] = {
                "n": len(vals),
                "median_ms": float(np.median(vals)),
                "p90_ms": float(np.percentile(vals, 90)),
                "min_ms": float(vals.min()),
                "max_ms": float(vals.max()),
                "missed": len(use) - len(vals),
            }
    return rows, summary


def write_rows(rows: list[dict], path: Path | str) -> None:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    with target.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            [
                "frame",
                "leg",
                "event",
                "t_s",
                "touch_ms",
                "loaded_ms",
                "release_ms",
                "pre",
            ]
        )
        for r in rows:
            ms = [
                "" if not np.isfinite(r.get(k, np.nan)) else f"{1e3 * r[k]:.1f}"
                for k in ("touch", "loaded", "release")
            ]
            w.writerow(
                [
                    r["frame"],
                    r["leg"],
                    r["event"],
                    f"{r['t_s']:.4f}",
                    *ms,
                    int(r["pre"]),
                ]
            )


def render_summary(summary: dict) -> str:
    syncs = [(f, round(t, 3)) for f, t in summary["syncs"]]
    pre_note = (
        f"{summary['events']} events; {summary['pre']} already in the target state "
        "(a lift too short to read as released, or the sync is off)"
    )
    lines = [f"syncs (frame, robot s): {syncs}", pre_note]
    for key, label in (
        ("touch", "touchdown -> TOUCH/LOADED"),
        ("loaded", "touchdown -> LOADED"),
        ("release", "lift-off -> released"),
    ):
        if key in summary:
            e = summary[key]
            lines.append(
                f"  {label:26s} n {e['n']:3d}  median {e['median_ms']:5.0f} ms  "
                f"p90 {e['p90_ms']:5.0f}  min {e['min_ms']:5.0f}  "
                f"max {e['max_ms']:5.0f}  "
                f"not seen {e['missed']}"
            )
    return "\n".join(lines) + "\n"
