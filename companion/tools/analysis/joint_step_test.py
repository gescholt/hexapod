#!/usr/bin/env python3
"""Joint step response and sine sweep on one leg, with a full session recording.

Robot on a stand with every foot in the air. In maintenance joint-target mode the
chosen leg's femur and tibia get goal steps (0 -> +A -> 0 -> -A -> 0 for each
amplitude) and then a sine sweep, while the other joints hold centre. The present
positions (joint_state, 50 Hz), the goals and servo status are recorded as a standard
session (one event per step), for fitting a servo model (stiffness, damping, delay)
and for ``hexapod-cli analyze walk`` (goal -> joint lag).

    uv run python tools/analysis/joint_step_test.py --dry-run
    uv run python tools/analysis/joint_step_test.py --leg 1 --yes
    uv run python tools/analysis/joint_step_test.py --leg 2 --amplitudes 10 30 \
        --no-sweep --yes

At the end it prints, per step, the 10-90 % rise time, the time to the first
movement past 0.5 deg, the overshoot and the settled error, so a bad recording shows
before the robot is packed away.

Start-up: present positions are read first and set as the targets before torque goes
on (nothing jumps), then every joint ramps to centre over ``--ramp`` seconds.
Safety: the RC kill stays live; the script always disables torque, cuts DYNAMIXEL
power and leaves maintenance, even on error. Nothing moves without ``--yes``.
"""

from __future__ import annotations

import argparse
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np

from maint_session import add_common_args, enable_torque, maintenance_session

sys.path.insert(0, "src")

from hexapod_protocol import api  # noqa: E402
from hexapod_protocol import telemetry as tlm  # noqa: E402

STREAMS = (
    (tlm.StreamId.JOINT_STATE, 50),
    (tlm.StreamId.SERVO_GOALS, 50),
    (tlm.StreamId.SERVO_STATUS, 50),
    (tlm.StreamId.HEALTH, 10),
)
JOINTS = {"coxa": 0, "femur": 1, "tibia": 2}
CMD_HZ = 50.0  # the firmware writes goals to the bus at 50 Hz


def plan(args) -> list[tuple[str, int, float, float]]:
    """[(label, joint, target_deg, hold_s)] for the steps, in order."""
    out = []
    for name in args.joints:
        j = JOINTS[name]
        for a in args.amplitudes:
            for target in (a, 0.0, -a, 0.0):
                out.append((f"{name} {target:+.0f}", j, float(target), args.hold))
    return out


def print_plan(args) -> None:
    steps = plan(args)
    print(f"leg {args.leg} (all feet in the air), joints {', '.join(args.joints)}")
    print(f"steps (deg from centre, {args.hold:.1f} s each): "
          + ", ".join(s[0] for s in steps))
    total = args.ramp + len(steps) * args.hold
    if args.sweep:
        print(f"sine sweep {args.sweep_amp:.0f} deg, {args.f0:.1f} -> {args.f1:.1f} Hz "
              f"over {args.sweep_s:.0f} s per joint")
        total += args.sweep_s * len(args.joints)
    print(f"total ~{total:.0f} s plus setup")


def step_metrics(t: np.ndarray, q: np.ndarray, t0: float, q0: float, q1: float,
                 hold: float) -> dict | None:
    """Rise time, dead time, overshoot and settled error of one step (deg, s)."""
    sel = (t >= t0) & (t < t0 + hold)
    if sel.sum() < 5 or abs(q1 - q0) < 1.0:
        return None
    tt, x = t[sel] - t0, (q[sel] - q0) / (q1 - q0)  # 0 -> 1 normalised
    def first(level):
        k = np.flatnonzero(x >= level)
        return float(tt[k[0]]) if len(k) else math.nan
    moved = np.flatnonzero(np.abs(q[sel] - q0) > 0.5)
    return {
        "dead_s": float(tt[moved[0]]) if len(moved) else math.nan,
        "rise_s": first(0.9) - first(0.1),
        "overshoot_pct": max(0.0, 100.0 * (float(x.max()) - 1.0)),
        "settled_err_deg": float(np.mean(q[sel][-5:]) - q1),
    }


class JointLog:
    """Present joint angles (deg) from joint_state, with host arrival times."""

    def __init__(self):
        self.lock = threading.Lock()
        self.latest: dict[int, float] = {}
        self.trace: list[tuple[float, np.ndarray]] = []

    def __call__(self, name: str, record) -> None:
        if name != "joint_state":
            return
        q = np.full(18, np.nan)
        for a in record.joints:
            if 0 <= a.leg < 6 and 0 <= a.joint < 3:
                q[3 * a.leg + a.joint] = a.angle_centideg / 100.0
        with self.lock:
            self.trace.append((time.monotonic(), q))
            self.latest.update({i: v for i, v in enumerate(q) if np.isfinite(v)})

    def present(self, timeout: float = 3.0) -> np.ndarray:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self.lock:
                if len(self.latest) == 18:
                    return np.array([self.latest[i] for i in range(18)])
            time.sleep(0.05)
        raise RuntimeError("no joint_state from all 18 joints")


def run(args) -> Path:
    notes = (f"joint_step_test leg={args.leg} joints={args.joints} "
             f"amplitudes={args.amplitudes} sweep={args.sweep}")
    joints = JointLog()
    leg = args.leg - 1
    marks: list[tuple[str, int, float, float, float]] = []  # label, joint, t0, q0, q1
    with maintenance_session(args, notes, STREAMS, on_record=joints) as session:
        client, logger = session.client, session.logger
        client.set_maint_control_mode(api.MAINT_CONTROL_JOINT_TARGETS)
        start = joints.present()
        held = client.set_all_joint_targets([round(100 * v) for v in start])
        if held is None or not held.ok:
            raise RuntimeError(f"hold-present targets rejected: {held}")
        enable_torque(client)
        logger.mark_event("ramp", "present -> centre")
        n = max(1, int(args.ramp * CMD_HZ))
        for k in range(1, n + 1):  # smooth (cosine) ramp to centre
            s = 0.5 - 0.5 * math.cos(math.pi * k / n)
            client.set_all_joint_targets([round(100 * v * (1 - s)) for v in start])
            time.sleep(1.0 / CMD_HZ)
        time.sleep(1.0)
        current = {j: 0.0 for j in JOINTS.values()}
        for label, j, target, hold in plan(args):
            r = client.set_joint_target(leg, j, round(100 * target))
            t0 = time.monotonic()
            if r is None or not r.ok:
                raise RuntimeError(f"{label}: target rejected: {r}")
            logger.mark_event("step", label, leg=args.leg, joint=j,
                              from_deg=current[j], to_deg=target)
            marks.append((label, j, t0, current[j], target))
            current[j] = target
            print(f"  {label}")
            time.sleep(hold)
        if args.sweep:
            for name in args.joints:
                sweep(client, logger, args, leg, JOINTS[name], name)
        logger.mark_event("done", "steps and sweeps finished")
    print_metrics(joints, marks, leg, args.hold)
    return session.dir


def sweep(client, logger, args, leg: int, j: int, name: str) -> None:
    """Linear chirp f0 -> f1 on one joint, commanded at CMD_HZ."""
    logger.mark_event("sweep", name, leg=args.leg, joint=j, amp_deg=args.sweep_amp,
                      f0=args.f0, f1=args.f1, seconds=args.sweep_s)
    print(f"  sweep {name}")
    t0 = time.monotonic()
    k = (args.f1 - args.f0) / args.sweep_s
    while (tau := time.monotonic() - t0) < args.sweep_s:
        phase = 2 * math.pi * (args.f0 * tau + 0.5 * k * tau * tau)
        client.set_joint_target(leg, j, round(100 * args.sweep_amp * math.sin(phase)))
        time.sleep(1.0 / CMD_HZ)
    client.set_joint_target(leg, j, 0)
    time.sleep(1.0)


def print_metrics(joints: JointLog, marks: list, leg: int, hold: float) -> None:
    if not joints.trace or not marks:
        return
    t = np.array([s[0] for s in joints.trace])
    q = np.array([s[1] for s in joints.trace])
    print("\nstep           dead ms  rise ms  overshoot  settled err")
    for label, j, t0, q0, q1 in marks:
        m = step_metrics(t, q[:, 3 * leg + j], t0, q0, q1, hold)
        if m:
            print(f"  {label:12s} {1e3 * m['dead_s']:7.0f}  "
                  f"{1e3 * m['rise_s']:7.0f}  {m['overshoot_pct']:8.1f}%  "
                  f"{m['settled_err_deg']:+9.2f} deg")
    print("(host arrival times: dead time includes USB and the 50 Hz read)")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--leg", type=int, default=1, choices=range(1, 7), help="1..6")
    ap.add_argument("--joints", nargs="+", choices=sorted(JOINTS),
                    default=["femur", "tibia"])
    ap.add_argument("--amplitudes", type=float, nargs="+",
                    default=[10.0, 30.0, 60.0], help="deg from centre")
    ap.add_argument("--hold", type=float, default=1.0, help="s per step")
    ap.add_argument("--ramp", type=float, default=3.0,
                    help="s from present to centre")
    ap.add_argument("--no-sweep", dest="sweep", action="store_false")
    ap.add_argument("--sweep-amp", type=float, default=10.0, help="deg")
    ap.add_argument("--f0", type=float, default=0.5, help="Hz")
    ap.add_argument("--f1", type=float, default=5.0, help="Hz")
    ap.add_argument("--sweep-s", type=float, default=20.0)
    add_common_args(ap, "joint_step")
    ap.add_argument("--yes", action="store_true",
                    help="every foot is in the air (robot on a stand): move")
    args = ap.parse_args()
    if max(args.amplitudes) > 75 or args.sweep_amp > 30:
        ap.error("amplitudes above 75 deg (sweep above 30) are not allowed")
    print_plan(args)
    if args.dry_run or not args.yes:
        if not args.dry_run:
            print("not moving without --yes")
        return 0
    session = run(args)
    print(f"done: {session}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
