"""A synthetic recorded walk with known truth, for the walking-analysis tests.

Writes a real session directory through :class:`data.session_logger.SessionLogger`
whose raw frames use the firmware's wire layouts (see ``replay_fixtures``), so the
analysis runs exactly as on a robot recording. The walk is a tripod in body frame
B (forward = +y) planned with :class:`data.leg_kinematics.LegKinematics`:

- legs stand still, walk ``WALK_S`` seconds (stride and lift fade in and out over
  ``RAMP_S``), then stand still again;
- ``servo_goals`` = IK of the commanded feet at 50 Hz; ``joint_state`` = the same
  goals ``SERVO_LAG_S`` late (a pure delay);
- ``contact_state`` at 100 Hz follows the true touchdowns/lift-offs (the delayed
  feet): TOUCH ``TOUCH_DELAY_S`` and LOADED ``LOADED_DELAY_S`` after touchdown,
  RELEASE ``RELEASE_DELAY_S`` after lift-off, then AIR;
- the host clock drifts by ``CLOCK_PPM`` and arrives 4 ms late with jitter.

:class:`WalkTruth` carries what the analysis should recover.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from hexapod_protocol import telemetry as tlm

from .replay_fixtures import _frame

STILL_S = 1.0
WALK_S = 6.0
RAMP_S = 0.2
PERIOD_S = 0.8
STRIDE_MM = 40.0
LIFT_MM = 30.0
SERVO_LAG_S = 0.040
TOUCH_DELAY_S = 0.030
LOADED_DELAY_S = 0.060
RELEASE_DELAY_S = 0.100
CLOCK_PPM = 400.0
ROBOT_T0_MS = 900_000
GROUP_A = (0, 2, 4)


@dataclass
class WalkTruth:
    walk_start_s: float  # robot clock, commanded
    forward_mm: float  # true body displacement (start frame)
    events: list = field(
        default_factory=list
    )  # (robot s, leg 0..5, "down"|"up"), true feet
    servo_lag_s: float = SERVO_LAG_S
    clock_ppm: float = CLOCK_PPM


def _envelope(t: float) -> float:
    """Stride/lift amplitude 0..1 over the walk (robot s from walk start)."""
    if t <= 0.0 or t >= WALK_S:
        return 0.0
    return min(1.0, t / RAMP_S, (WALK_S - t) / RAMP_S)


def _offsets(t: float) -> tuple[np.ndarray, np.ndarray]:
    """Commanded forward offset and lift (6,) of each foot from home (mm) at t."""
    a = _envelope(t)
    dy, dz = np.zeros(6), np.zeros(6)
    for leg in range(6):
        phase = (t / PERIOD_S + (0.0 if leg in GROUP_A else 0.5)) % 1.0
        if phase < 0.5:  # stance: foot moves back
            dy[leg] = STRIDE_MM / 2 - STRIDE_MM * phase / 0.5
        else:  # swing: forward and up
            s = (phase - 0.5) / 0.5
            dy[leg] = -STRIDE_MM / 2 + STRIDE_MM * s
            dz[leg] = LIFT_MM * math.sin(math.pi * s)
        dy[leg] *= a
        dz[leg] *= a
    return dy, dz


def _true_motion() -> tuple[float, list]:
    """Body motion the planted feet imply, and the foot events (walk time)."""
    dt = 0.0005
    ts = np.arange(0.0, WALK_S + dt, dt)
    forward = 0.0
    events = []
    prev_dy, prev_dz = _offsets(0.0)
    for t in ts[1:]:
        dy, dz = _offsets(t)
        planted = (dz <= 1e-9) & (prev_dz <= 1e-9)
        if planted.any():
            forward += -float(np.mean(dy[planted] - prev_dy[planted]))
        for leg in range(6):
            if prev_dz[leg] <= 1e-9 < dz[leg]:
                events.append((t, leg, "up"))
            elif dz[leg] <= 1e-9 < prev_dz[leg]:
                events.append((t, leg, "down"))
        prev_dy, prev_dz = dy, dz
    return forward, events


def _angles_payload(q: np.ndarray, with_flags: bool) -> bytes:
    body = bytes([18])
    for leg in range(6):
        for joint in range(3):
            cdeg = round(math.degrees(q[leg, joint]) * 100)
            body += struct.pack("<BBh", leg, joint, cdeg)
            if with_flags:
                body += bytes([0])
    return body


def _contact_payload(states: list[int]) -> bytes:
    return b"".join(struct.pack("<BBh", s, 200, 40 if s == 3 else 0) for s in states)


def _servo_payload(stance: np.ndarray, q: np.ndarray) -> bytes:
    body = bytes([18])
    for leg in range(6):
        for joint in range(3):
            sid = 3 * leg + joint + 1
            pos = 2048 + round(math.degrees(q[leg, joint]) * 4096 / 360)
            load = 300 if stance[leg] else 100  # 0.1 % units
            body += struct.pack("<BIhhHbBB", sid, pos, 0, load, 12000, 38, 0, 1)
    return body


def build_walk_session(out_dir: Path, seed: int = 0):
    """Write the walk; return ``(SessionReplay, WalkTruth)``."""
    from data import session_logger
    from data.leg_kinematics import LegKinematics
    from data.session_logger import SessionLogger
    from data.session_replay import SessionReplay

    rng = np.random.default_rng(seed)
    kin = LegKinematics()
    home = kin.home_feet()
    forward, walk_events = _true_motion()
    t0 = ROBOT_T0_MS / 1000.0
    walk_start = t0 + STILL_S
    events = [(walk_start + t + SERVO_LAG_S, leg, kind) for t, leg, kind in walk_events]
    truth = WalkTruth(walk_start_s=walk_start, forward_mm=forward, events=events)

    def q_at(t_robot: float) -> np.ndarray:
        dy, dz = _offsets(t_robot - walk_start)
        feet = home.copy()
        feet[:, 1] += dy
        feet[:, 2] += dz
        return np.array([kin.angles_for_body(i, feet[i]) for i in range(6)])

    def contact_states(t_robot: float) -> list[int]:
        out = []
        for leg in range(6):
            last = [
                (te, kind) for te, lg, kind in events if lg == leg and te <= t_robot
            ]
            if not last:
                out.append(3)
                continue
            te, kind = last[-1]
            age = t_robot - te
            if kind == "down":
                out.append(
                    3 if age >= LOADED_DELAY_S else 2 if age >= TOUCH_DELAY_S else 0
                )
            else:
                out.append(
                    3
                    if age < RELEASE_DELAY_S
                    else 4
                    if age < RELEASE_DELAY_S + 0.02
                    else 0
                )
        return out

    logger = SessionLogger(
        out_dir=out_dir,
        robot_name="walk-fixture",
        firmware={"device": "hexapod", "fw": "fixture"},
    )
    end_ms = ROBOT_T0_MS + int(1000 * (2 * STILL_S + WALK_S))
    frames = []
    for ms in range(ROBOT_T0_MS, end_ms, 10):
        t = ms / 1000.0
        if ms % 20 == 0:
            goal = q_at(t)
            meas = q_at(t - SERVO_LAG_S)
            stance = np.array([s == 3 for s in contact_states(t)])
            frames.append((ms, tlm.StreamId.SERVO_GOALS, _angles_payload(goal, True)))
            frames.append((ms, tlm.StreamId.JOINT_STATE, _angles_payload(meas, False)))
            frames.append((ms, tlm.StreamId.SERVO_STATUS, _servo_payload(stance, meas)))
        frames.append(
            (ms, tlm.StreamId.CONTACT_STATE, _contact_payload(contact_states(t)))
        )
        if ms % 100 == 0:
            batt = 12000 - int(200 * (ms - ROBOT_T0_MS) / (end_ms - ROBOT_T0_MS))
            frames.append(
                (ms, tlm.StreamId.HEALTH, struct.pack("<IBBIH", ms, 7, 0, 0, batt))
            )
    host0_ns = 1_700_000_000_000_000_000
    real_now = session_logger._now_ns
    try:
        for ms, sid, payload in frames:
            rel = (ms - ROBOT_T0_MS) / 1000.0
            host_s = rel * (1 + CLOCK_PPM * 1e-6) + 0.004 + rng.uniform(0, 0.002)
            stamp = host0_ns + int(host_s * 1e9)
            session_logger._now_ns = lambda stamp=stamp: (
                stamp
            )  # arrival time on the host
            logger.log_raw_frame(_frame(int(sid), payload, ms))
    finally:
        session_logger._now_ns = real_now
    logger.close()
    return SessionReplay(logger.dir), truth


def video_events_csv(
    truth: WalkTruth, path: Path, sync_frame: int = 500, fps: float = 240.0
) -> float:
    """Write the true foot events as video frames, with ``sync_frame`` at the first
    visible leg motion; return its robot time."""
    t_sync = truth.walk_start_s + truth.servo_lag_s
    with path.open("w", encoding="utf-8") as f:
        f.write("frame,leg,event\n")
        for t, leg, kind in truth.events:
            f.write(f"{sync_frame + math.ceil((t - t_sync) * fps)},{leg + 1},{kind}\n")
    return t_sync
