#!/usr/bin/env python3
"""Scripted twist sequence with a full session recording, for walking tests.

Runs a list of body-twist segments (forward, sideways, turn, curve, ...) through
the maintenance gait pipeline, like straight_walk_test.py, and records the whole
run as a standard session directory (SessionLogger: raw frames + decoded JSONL +
one event per segment), ready for ``hexapod-cli analyze walk|odometry|
contact-timing``.

    uv run python tools/analysis/twist_sequence_test.py --dry-run
    uv run python tools/analysis/twist_sequence_test.py --yes
    uv run python tools/analysis/twist_sequence_test.py --script my_moves.csv --yes
    uv run python tools/analysis/twist_sequence_test.py --profile 5.76 38 --yes

Script CSV columns: ``seconds,vx,vy,wz,label`` (normalised twist, -1..1: vx
forward, vy left, wz yaw CCW). Each segment is followed by ``--pause`` seconds
of zero twist so the feet settle and the floor position can be marked. Without
``--script`` the built-in sequence below runs.

``--profile RAD_S RAD_S2`` sets each servo's motion profile in RAM before
walking (lost at power-off): Moving Speed / Goal Acceleration on the Protocol
1.0 table, Profile Velocity / Profile Acceleration on MX(2.0). The servo then
ramps to each 50 Hz goal instead of stepping. Protocol 1.0 caps Goal
Acceleration at 254 x 8.583 deg/s^2 = 38 rad/s^2. ``--profile 0 0`` puts
stock servos back (0 = no limit). Values are written through DXL_SET_PARAM and
read back.

Safety: the robot must be on the floor with space for every segment, or
suspended; the RC kill stays live. The script always stops motion, disables
torque, cuts DYNAMIXEL power and leaves maintenance, even on error. Nothing
moves without ``--yes``.
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

from maint_session import add_common_args, enable_torque, maintenance_session

sys.path.insert(0, "src")

from hexapod_protocol import api  # noqa: E402
from hexapod_protocol import telemetry as tlm  # noqa: E402

STREAMS = (
    (tlm.StreamId.JOINT_STATE, 50),
    (tlm.StreamId.SERVO_GOALS, 50),
    (tlm.StreamId.SERVO_STATUS, 50),
    (tlm.StreamId.CONTACT_STATE, 100),
    (tlm.StreamId.I2C_SENSORS_RAW, 100),
    (tlm.StreamId.CONTROL_STATE, 20),
    (tlm.StreamId.HEALTH, 10),
)
GAITS = {"tripod": api.GAIT_TRIPOD, "ripple": api.GAIT_RIPPLE, "wave": api.GAIT_WAVE}
TWIST_PERIOD_S = 0.2
MAX_REJECTED = 5  # consecutive refused twists (1 s) before aborting


@dataclass
class Segment:
    seconds: float
    vx: float
    vy: float
    wz: float
    label: str


DEFAULT_SEQUENCE = (
    Segment(6.0, 0.5, 0.0, 0.0, "forward"),
    Segment(6.0, -0.5, 0.0, 0.0, "backward"),
    Segment(6.0, 0.0, 0.5, 0.0, "left"),
    Segment(6.0, 0.0, -0.5, 0.0, "right"),
    Segment(6.0, 0.0, 0.0, 0.5, "turn_ccw"),
    Segment(6.0, 0.0, 0.0, -0.5, "turn_cw"),
    Segment(8.0, 0.5, 0.0, 0.3, "curve_left"),
)


def read_script(path: Path) -> list[Segment]:
    with path.open(newline="", encoding="utf-8") as f:
        rows = [
            Segment(
                float(r["seconds"]),
                float(r["vx"]),
                float(r["vy"]),
                float(r["wz"]),
                r.get("label", "").strip() or f"segment_{i}",
            )
            for i, r in enumerate(csv.DictReader(f))
        ]
    for s in rows:
        if s.seconds <= 0 or max(abs(s.vx), abs(s.vy), abs(s.wz)) > 1.0:
            raise ValueError(f"bad segment (seconds > 0, |twist| <= 1): {s}")
    return rows


def profile_registers(
    protocol: int, rad_s: float, rad_s2: float
) -> list[tuple[int, int]]:
    """``[(DXL_PARAM_*, raw value)]`` for a motion profile on one servo table.

    0 means no limit on both tables, so ``--profile 0 0`` puts stock servos back.
    """
    rpm = rad_s * 60.0 / (2 * math.pi)

    def raw(value: float, unit: float, top: int) -> int:
        return 0 if value <= 0 else max(1, min(top, round(value / unit)))

    if protocol == 1:
        # Moving Speed 0.114 rpm/unit; Goal Acceleration 8.583 deg/s^2/unit
        return [
            (api.DXL_PARAM_MOVING_SPEED, raw(rpm, 0.114, 1023)),
            (api.DXL_PARAM_GOAL_ACCELERATION, raw(math.degrees(rad_s2), 8.583, 254)),
        ]
    # MX(2.0): Profile Velocity 0.229 rpm/unit; Profile Acceleration 214.577 rev/min^2
    rev_min2 = rad_s2 / (2 * math.pi) * 3600.0
    return [
        (api.DXL_PARAM_PROFILE_VELOCITY, raw(rpm, 0.229, 32767)),
        (api.DXL_PARAM_PROFILE_ACCELERATION, raw(rev_min2, 214.577, 32767)),
    ]


def print_plan(args, segments: list[Segment]) -> None:
    total = sum(s.seconds + args.pause for s in segments) + args.settle
    print(
        f"gait {args.gait}, params body {args.body_height} stride {args.stride} "
        f"step {args.step_height} duty {args.duty} speed {args.speed}"
    )
    if args.profile:
        for proto in (1, 2):
            regs = ", ".join(
                f"param {p} = {v}" for p, v in profile_registers(proto, *args.profile)
            )
            rad_s, rad_s2 = args.profile
            print(f"profile {rad_s} rad/s, {rad_s2} rad/s^2 -> P{proto}.0: {regs}")
    for s in segments:
        twist = f"vx {s.vx:+.2f} vy {s.vy:+.2f} wz {s.wz:+.2f}"
        print(f"  {s.label:14s} {s.seconds:4.1f} s  {twist}")
    print(f"total ~{total:.0f} s plus setup")


def run(args, segments: list[Segment]) -> Path:
    notes = f"twist_sequence_test gait={args.gait} profile={args.profile}"
    with maintenance_session(args, notes, STREAMS) as session:
        client, logger = session.client, session.logger
        if args.profile:
            for servo in session.servos:
                for param, value in profile_registers(servo.protocol, *args.profile):
                    res = client.dxl_set_param(servo.id, param, value)
                    sp = res.set_param() if res else None
                    if sp is None or not sp.verified:
                        raise RuntimeError(
                            f"servo {servo.id} param {param}={value} failed: {sp}"
                        )
            logger.mark_event(
                "profile", f"{args.profile[0]} rad/s {args.profile[1]} rad/s^2"
            )
        # Same order as straight_walk_test.py: gait-pipeline mode (sent twice,
        # as there), then torque; the pipeline seeds its goals from the present
        # positions, so nothing is snapped to centre.
        client.set_maint_control_mode(api.MAINT_CONTROL_GAIT_PIPELINE)
        time.sleep(0.2)
        client.set_maint_control_mode(api.MAINT_CONTROL_GAIT_PIPELINE)
        enable_torque(client)
        time.sleep(0.5)
        try:
            client.set_gait(GAITS[args.gait])
            client.set_gait_params(
                args.body_height, args.stride, args.step_height, args.duty, args.speed
            )
            logger.mark_event("settle", "standing still before the first segment")
            time.sleep(args.settle)
            for seg in segments:
                drive(client, logger, seg)
                logger.mark_event("pause", seg.label)
                time.sleep(args.pause)
        finally:
            client.stop_motion()
            time.sleep(0.5)
    return session.dir


def drive(client, logger, seg: Segment) -> None:
    """Send one segment's twist every TWIST_PERIOD_S, then zero twist."""
    print(f"{seg.label}: {seg.seconds:.1f} s")
    logger.mark_event(
        "segment", seg.label, vx=seg.vx, vy=seg.vy, wz=seg.wz, seconds=seg.seconds
    )
    deadline = time.monotonic() + seg.seconds
    rejected = 0
    while time.monotonic() < deadline:
        res = client.set_body_twist(seg.vx, seg.vy, seg.wz)
        if res is None or not res.ok or not res.motion_allowed:
            # One lost reply is not a reason to stop; a gate that stays shut
            # (kill switch, fault, maintenance lost) is.
            rejected += 1
            print(f"  twist not accepted ({rejected}): {res}")
            if rejected >= MAX_REJECTED:
                raise RuntimeError(f"twist rejected {rejected}x: {res}")
        else:
            rejected = 0
        time.sleep(TWIST_PERIOD_S)
    client.set_body_twist(0.0, 0.0, 0.0)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--script", type=Path, help="seconds,vx,vy,wz,label CSV")
    ap.add_argument("--gait", choices=sorted(GAITS), default="tripod")
    ap.add_argument("--body-height", type=int, default=132, help="mm")
    ap.add_argument("--stride", type=int, default=60, help="mm")
    ap.add_argument("--step-height", type=int, default=30, help="mm")
    ap.add_argument("--duty", type=int, default=159, help="0..255")
    ap.add_argument("--speed", type=int, default=128, help="0..255")
    ap.add_argument("--profile", type=float, nargs=2, metavar=("RAD_S", "RAD_S2"))
    ap.add_argument(
        "--pause", type=float, default=3.0, help="s of zero twist after each segment"
    )
    ap.add_argument(
        "--settle", type=float, default=2.0, help="s standing before the first segment"
    )
    add_common_args(ap, "twist_sequence")
    ap.add_argument(
        "--yes", action="store_true", help="the robot has room (or is suspended): move"
    )
    args = ap.parse_args()
    segments = read_script(args.script) if args.script else list(DEFAULT_SEQUENCE)
    print_plan(args, segments)
    if args.dry_run or not args.yes:
        if not args.dry_run:
            print("not moving without --yes")
        return 0
    session = run(args, segments)
    print(f"done: {session}")
    print(f"next: uv run hexapod-cli analyze walk {session}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
