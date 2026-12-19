"""What the sim predicts for the robot's gait commands, before the robot runs them.

    uv run python analysis/robot_predict.py            # ~10 s on 24 cores; results/robot_predict.csv

The builder's firmware tripod (sim/firmware_gait.py) at its default gait settings (stride
60 mm, step height 30 mm) for each twist a robot session sends with set_body_twist (normalised
[-1, 1]: forward, left, yaw CCW), at three speed settings (speed_x255 0 / 128 / 255 = step
periods 120 / 80 / 60 ms), with three servo chains: "stock" = the firmware as it is (50 Hz
goals, no motion profile) and "profile" = our proposed Profile Velocity 5.76 rad/s and
Profile Acceleration 60 rad/s^2 (params.yaml nominal; registers 112 = 240 and 108 = 160 in
MX-28 Protocol 2.0 units of 0.229 rpm and 214.577 rev/min^2) and "p1" = the same speed with
the 38 rad/s^2 acceleration cap of the Protocol 1.0 table the firmware uses by default.

Per row: the speed the gait would give with feet that never slip (v_gait, wz_gait), the sim's
body-frame speed and yaw rate over 2..8 s, peak and 95th-percentile joint torque, share of
steps with some servo at stall (sat), smallest static margin (p5), largest tilt, and ticks
where our IK hit a joint limit. On the day: tape-measure distance over a timed run, read the
heading from the video, and compare with vx_sim / wz_sim; the servo load log gives peak
and sat. Not modelled: the firmware's command shaper (twist ramps), its 5% reach margin.
"""
from __future__ import annotations

import sys
from dataclasses import dataclass
from itertools import product
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.kinematics import Geometry, solve_ik, stance_feet  # noqa: E402
from sim.firmware import Firmware, build  # noqa: E402
from sim.firmware_gait import FirmwareGait, expected_twist, step_period  # noqa: E402
from sim.rollout import CTRL_HZ, Margin, Tilt, Torque, rollout, rpy  # noqa: E402
from sim.runner import run_many, write_rows  # noqa: E402
from sim.scene import Scene, model  # noqa: E402

P = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
G = Geometry.load()
TAU_LIM = P["servo"]["torque_limit"]
T_END, T_FROM = 8.0, 2.0
STRIDE, STEP_H = 0.060, 0.030               # firmware defaults (applyRobotKinematicsProfile)
COMMANDS = {
    "fwd_0.25": (0.25, 0, 0), "fwd_0.5": (0.5, 0, 0), "fwd_0.75": (0.75, 0, 0), "fwd_1.0": (1.0, 0, 0),
    "back_0.5": (-0.5, 0, 0), "left_0.5": (0, 0.5, 0), "right_0.5": (0, -0.5, 0),
    "turn_0.5": (0, 0, 0.5), "turn_1.0": (0, 0, 1.0), "curve": (0.5, 0, 0.5), "diagonal": (0.5, 0.5, 0),
}
SPEEDS = (0, 128, 255)
# "p1": the most the firmware's default Protocol 1.0 table allows (Moving Speed 482, Goal
# Acceleration capped at 254 = 38 rad/s^2): what `twist_sequence_test.py --profile 5.76 38` sets
SERVOS = {"stock": Scene(profile_velocity=0.0, profile_accel=0.0), "profile": Scene(),
          "p1": Scene(profile_accel=38.0)}
# "firmware": the robot's gait pipeline itself (sim/firmware.py, C++ in the loop: gait
# engine, body/leg IK, reach limit, servo-map clamp). "python": our re-implementation of
# its keyframe table (sim/firmware_gait.py) through our IK, kept for comparison.
SOURCES = ("firmware", "python")


@dataclass(frozen=True)
class Job:
    command: str
    speed_x255: int
    servo: str
    source: str = "firmware"


def evaluate(job: Job) -> dict:
    twist = COMMANDS[job.command]
    tau = step_period(job.speed_x255)
    home = stance_feet(G, P["stance"]["foot_reach"], P["stance"]["body_height"])
    track, clamps = [], [0]
    if job.source == "firmware":
        fw = Firmware()
        fw.set_gait("tripod")
        fw.set_params(132, round(1e3 * STRIDE), round(1e3 * STEP_H), 159, job.speed_x255)
        fw.set_twist(*twist)
        dt_ms = round(1000 / CTRL_HZ)

        def policy(t, d):
            track.append((t, d.qpos[0], d.qpos[1], rpy(d)[2]))
            q, clamped, _, _ = fw.update(dt_ms)
            clamps[0] += int(clamped.any())
            return q
    else:
        gait = FirmwareGait(home, STRIDE, STEP_H, tau)

        def policy(t, d):
            track.append((t, d.qpos[0], d.qpos[1], rpy(d)[2]))
            res = solve_ik(G, gait.feet(1.0 / CTRL_HZ, twist), mode="clamp")
            clamps[0] += int(res.clamped.any())
            return res.q

    res = rollout(model(SERVOS[job.servo]), policy, T_END, settle=0.0, t_meas=T_FROM,
                  probes=[Torque(TAU_LIM), Tilt(), Margin()], fall_z=None)
    tr = np.array(track)
    tr = tr[tr[:, 0] >= T_FROM]
    yaw = np.unwrap(tr[:, 3])
    dxy = np.diff(tr[:, 1:3], axis=0)
    mid = 0.5 * (yaw[1:] + yaw[:-1])
    c, s = np.cos(mid), np.sin(mid)
    body = np.stack([c * dxy[:, 0] + s * dxy[:, 1], -s * dxy[:, 0] + c * dxy[:, 1]], axis=1).sum(0)
    dt = tr[-1, 0] - tr[0, 0]
    vg = expected_twist(twist, STRIDE, tau)
    return {"command": job.command, "vx_n": twist[0], "vy_n": twist[1], "wz_n": twist[2],
            "speed_x255": job.speed_x255, "step_ms": round(1e3 * tau), "servo": job.servo,
            "source": job.source,
            "vx_gait": round(vg[0], 4), "vy_gait": round(vg[1], 4), "wz_gait": round(vg[2], 3),
            "vx_sim": round(body[0] / dt, 4), "vy_sim": round(body[1] / dt, 4),
            "wz_sim": round((yaw[-1] - yaw[0]) / dt, 3),
            "peak": round(res["peak"], 2), "p95": round(res["p95"], 2), "sat": round(res["sat"], 3),
            "margin_p5": round(res["margin_p5"], 4), "max_tilt": round(res["tilt"], 1), "clamps": clamps[0]}


def main() -> None:
    build()  # compile the firmware once, before the worker pool forks
    jobs = [Job(c, s, v, src) for c, s, v, src in product(COMMANDS, SPEEDS, SERVOS, SOURCES)]
    rows = run_many(evaluate, jobs)
    out = ROOT / "results" / "robot_predict.csv"
    write_rows(out, rows, stride=STRIDE, step_height=STEP_H, t_end=T_END, t_from=T_FROM)
    print(f"{'command':10s} {'step':>4s} {'servo':7s} {'source':8s} | {'vx gait':>7s} {'sim':>6s} | {'vy gait':>7s} {'sim':>6s} | "
          f"{'wz gait':>7s} {'sim':>6s} | {'peak':>4s} {'sat':>5s} {'margin':>6s} {'tilt':>4s} {'clamp':>5s}")
    for r in rows:
        print(f"{r['command']:10s} {r['step_ms']:4d} {r['servo']:7s} {r['source']:8s} | {r['vx_gait']:7.3f} {r['vx_sim']:6.3f} | "
              f"{r['vy_gait']:7.3f} {r['vy_sim']:6.3f} | {r['wz_gait']:7.2f} {r['wz_sim']:6.2f} | "
              f"{r['peak']:4.2f} {100 * r['sat']:4.0f}% {1e3 * r['margin_p5']:5.0f}mm {r['max_tilt']:4.1f} {r['clamps']:5d}")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
