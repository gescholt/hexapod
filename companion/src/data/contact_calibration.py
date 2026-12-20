"""Suggest per-foot contact thresholds from two recorded sessions.

The firmware's contact estimator (``sensors/contact_estimator.cpp``) classifies each
foot from its Robotic Finger Sensor: NEAR when ``proximity >= near``, TOUCH when the
pressure delta (raw minus the captured baseline) reaches ``touch`` and LOADED at
``load``. All three default to 0, which leaves contact sensing disabled. This module
derives them from what each foot actually reads:

- an **air** session: the robot on a stand, feet off the floor and still, after
  ``hexapod-cli contact calibrate`` captured the pressure baseline;
- a **stand** session: the robot standing on the floor on all six feet.

Both need the ``i2c_sensors_raw`` stream. Per foot:

- baseline = median air pressure; noise = robust spread (1.4826 x MAD) of the air
  pressure; loaded = median stand pressure - baseline;
- ``touch`` = max(TOUCH_FRAC x loaded, NOISE_K x noise), ``load`` = max(LOAD_FRAC x
  loaded, touch + NOISE_K x noise); both must stay below the loaded reading;
- ``near`` = air proximity (99th percentile) + NEAR_FRAC x (floor proximity (1st
  percentile) - air proximity).

A foot whose readings do not separate air from floor gets no suggestion and a reason.
These are starting values: check them with a walk and ``hexapod-cli analyze walk``
(contact shares) or ``analyze contact-timing``.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .session_replay import SessionReplay

NUM_FEET = 6
TOUCH_FRAC = 0.3
LOAD_FRAC = 0.6
NEAR_FRAC = 0.5
NOISE_K = 6.0
U16_MAX = 0xFFFF


@dataclass
class FootThresholds:
    foot: int
    near: int | None = None
    touch: int | None = None
    load: int | None = None
    baseline: float | None = None
    noise: float | None = None
    loaded_delta: float | None = None
    prox_air: float | None = None
    prox_floor: float | None = None
    problems: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.problems and None not in (self.near, self.touch, self.load)


def raw_feet(replay: SessionReplay) -> tuple[np.ndarray, np.ndarray]:
    """Proximity and raw pressure per frame and foot from ``i2c_sensors_raw``:
    two (n, 6) float arrays, NaN where a foot is missing from a frame."""
    prox, pres = [], []
    for frame in replay.iter_decoded_frames():
        if frame.stream != "i2c_sensors_raw" or frame.record is None:
            continue
        p_row = np.full(NUM_FEET, np.nan)
        r_row = np.full(NUM_FEET, np.nan)
        for i, foot in enumerate(frame.record.feet[:NUM_FEET]):
            p_row[i] = foot.proximity
            r_row[i] = foot.pressure_raw
        prox.append(p_row)
        pres.append(r_row)
    shape = (len(prox), NUM_FEET)
    return (np.array(prox).reshape(shape), np.array(pres).reshape(shape))


def _robust_sd(x: np.ndarray) -> float:
    return float(1.4826 * np.median(np.abs(x - np.median(x))))


def suggest_thresholds(
    air_prox: np.ndarray,
    air_pres: np.ndarray,
    stand_prox: np.ndarray,
    stand_pres: np.ndarray,
    touch_frac: float = TOUCH_FRAC,
    load_frac: float = LOAD_FRAC,
    near_frac: float = NEAR_FRAC,
    noise_k: float = NOISE_K,
) -> list[FootThresholds]:
    """Thresholds per foot from (n, 6) proximity / pressure arrays of each session."""
    out = []
    for f in range(NUM_FEET):
        r = FootThresholds(foot=f)
        ap, ar = air_prox[:, f], air_pres[:, f]
        sp, sr = stand_prox[:, f], stand_pres[:, f]
        ap, ar, sp, sr = (v[np.isfinite(v)] for v in (ap, ar, sp, sr))
        if min(len(ap), len(ar), len(sp), len(sr)) < 10:
            r.problems.append(
                "fewer than 10 samples in a session (is i2c_sensors_raw recorded?)"
            )
            out.append(r)
            continue
        r.baseline = float(np.median(ar))
        r.noise = max(_robust_sd(ar), 1.0)
        r.loaded_delta = float(np.median(sr)) - r.baseline
        touch = max(touch_frac * r.loaded_delta, noise_k * r.noise)
        load = max(load_frac * r.loaded_delta, touch + noise_k * r.noise)
        if load >= r.loaded_delta:
            r.problems.append(
                f"standing adds {r.loaded_delta:.0f} counts, not clear of the air noise "
                f"({r.noise:.0f} counts sd): check the sensor and that the foot bears load"
            )
        r.prox_air = float(np.percentile(ap, 99))
        r.prox_floor = float(np.percentile(sp, 1))
        if r.prox_floor <= r.prox_air:
            r.problems.append(
                f"proximity on the floor ({r.prox_floor:.0f}) is not above proximity in the "
                f"air ({r.prox_air:.0f}): check the sensor window and the stand height"
            )
        near = r.prox_air + near_frac * (r.prox_floor - r.prox_air)
        if not r.problems:
            r.touch = int(min(round(touch), U16_MAX))
            r.load = int(min(round(load), U16_MAX))
            r.near = int(min(max(round(near), 1), U16_MAX))
        out.append(r)
    return out


def render_thresholds(rows: list[FootThresholds]) -> str:
    def f(v):
        return "-" if v is None else f"{v:.0f}"

    header = (
        f"{'foot':>4s} {'near':>6s} {'touch':>6s} {'load':>6s} | {'prox air':>8s} "
        f"{'floor':>6s} {'noise':>6s} {'loaded':>7s}  note"
    )
    lines = [header]
    for r in rows:
        note = "ok" if r.ok else "; ".join(r.problems)
        lines.append(
            f"{r.foot:4d} {f(r.near):>6s} {f(r.touch):>6s} {f(r.load):>6s} | "
            f"{f(r.prox_air):>8s} {f(r.prox_floor):>6s} {f(r.noise):>6s} "
            f"{f(r.loaded_delta):>7s}  {note}"
        )
    return "\n".join(lines)
