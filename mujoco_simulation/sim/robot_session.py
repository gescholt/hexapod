"""A sim walk recorded as `hexapod-cli log` records the robot: the dry run for
tools/robot_log.py and analysis/robot_replay.py. No protocol, no real time and no
raw_frames.bin, so the companion cannot read it; sim/fake_robot.py rehearses that chain.

    uv run python sim/robot_session.py --out runs/fake_session --twist 0.5 0 0 --seconds 10

Runs the firmware tripod (sim/firmware_gait.py) from a twist command, reads the robot
through sim/sensors.py (50 Hz positions, round-robin load, foot sensors and the contact
state machine) and writes a session folder like `hexapod-cli log`: telemetry.jsonl with the
streams joint_state, servo_goals, servo_status, contact_state, i2c_sensors_raw, leg_state
and health on the robot clock (plus a host clock with USB latency and jitter),
session.json and an empty events.jsonl. Alongside, what a robot session measures by hand:
  video_events.csv   frame, leg (1..6), event (down/up): each true touchdown and lift-off
                     (foot force) as the first 240 fps video frame that shows it
  truth.json         video fps, the sync frame (first leg motion), and the true end pose
                     in the start frame (dx forward, dy left, m; dyaw deg), like a tape
                     measure and floor marks would give
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.kinematics import Geometry, solve_ik, stance_feet  # noqa: E402
from sim.firmware_gait import FirmwareGait, step_period  # noqa: E402
from sim.rollout import rollout, rpy  # noqa: E402
from sim.scene import Scene, model  # noqa: E402
from sim.sensors import Sensors  # noqa: E402

P = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
ROBOT_T0_MS = 900_000            # robot clock at sim time 0 (uptime, arbitrary)
HOST_T0_NS = 1_765_000_000 * 10**9
VIDEO_OFFSET = 37                # video frame number at sim time 0
F_DOWN, F_UP = 0.5, 0.2          # N, foot force thresholds for the true events


def debounce(events: list, min_s: float = 0.02) -> list:
    """Drop contact flips shorter than min_s (a foot bouncing at touchdown), which nobody
    marks in a video: per leg, an event undone within min_s goes, with its undoing."""
    out = []
    for leg in range(6):
        ev = [e for e in events if e[1] == leg]
        keep: list = []
        for e in ev:
            if keep and keep[-1][2] != e[2] and e[0] - keep[-1][0] < min_s:
                keep.pop()
            elif not keep or keep[-1][2] != e[2]:
                keep.append(e)
        out += keep
    return sorted(out)


def record(out: Path, twist=(0.5, 0.0, 0.0), seconds: float = 10.0, stand: float = 1.0,
           scene: Scene = Scene(), stride: float = 0.060, step_height: float = 0.030,
           speed_x255: int = 128, seed: int = 0, fps: float = 240.0) -> dict:
    """Stand `stand` s, walk with `twist` until `seconds`, stand 1 s; write the session."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    g = Geometry.load()
    m = model(scene)
    sensors = Sensors(m, seed=seed)
    rng = np.random.default_rng(seed + 1)
    home = stance_feet(g, P["stance"]["foot_reach"], P["stance"]["body_height"])
    gait = FirmwareGait(home, stride, step_height, step_period(speed_x255))
    lines: list[str] = []
    state = {"last_q_t": -1.0, "k": 0, "goal": np.zeros(18), "feet": home.copy(), "start": None,
             "end": None, "q0": None, "onset": None}
    walk_end = stand + seconds

    def emit(t: float, stream: str, data: dict) -> None:
        robot_ms = ROBOT_T0_MS + int(round(1000 * t))
        host = HOST_T0_NS + int(1e9 * t) + int(1e6 * (4.0 + abs(rng.normal(0, 1.5))))
        lines.append(json.dumps({"host_time_ns": host, "robot_time_ms": robot_ms, "stream": stream,
                                 "data": data}, separators=(",", ":")))

    def policy(t, d):
        cmd = twist if stand <= t < walk_end else (0.0, 0.0, 0.0)
        feet = gait.feet(0.01, cmd)
        q = solve_ik(g, feet, mode="clamp").q
        obs = sensors.update(d, q)
        state["goal"], state["feet"] = q.ravel().copy(), feet
        if state["start"] is None and t >= stand - 1e-9:
            state["start"] = (d.qpos[0], d.qpos[1], rpy(d)[2])
        if obs.q_t > state["last_q_t"]:              # a 50 Hz dxl cycle: publish
            state["last_q_t"] = obs.q_t
            k = state["k"]
            state["k"] += 1
            emit(t, "joint_state", {"joints": [{"leg": i // 3, "joint": i % 3,
                                                "angle_centideg": int(round(100 * math.degrees(obs.q[i])))} for i in range(18)]})
            emit(t, "servo_goals", {"goals": [{"leg": i // 3, "joint": i % 3, "clamped": False,
                                               "angle_centideg": int(round(100 * math.degrees(state["goal"][i])))} for i in range(18)]})
            ticks = np.round(obs.q / sensors.tick_rad).astype(int) + 2048
            load = np.nan_to_num(obs.load) * 1000
            emit(t, "servo_status", {"servos": [{"id": i + 1, "position": int(ticks[i]), "velocity": 0,
                                                 "load": int(round(load[i])), "voltage_mv": 12000,
                                                 "temperature_c": 38, "hardware_error": 0,
                                                 "torque_enabled": True} for i in range(18)]})
            emit(t, "contact_state", {"feet": [{"state": int(obs.contact[i]), "confidence": 255,
                                                "pressure_delta": int(obs.pressure_delta[i])} for i in range(6)]})
            emit(t, "i2c_sensors_raw", {"feet": [{"proximity": int(obs.proximity[i]),
                                                  "pressure_raw": int(round(sensors.p_held[i]))} for i in range(6)]})
            emit(t, "leg_state", {"legs": []})       # as the robot: only maintenance targets fill it
            if k % 5 == 0:
                emit(t, "health", {"uptime_ms": ROBOT_T0_MS + int(1000 * t), "state": 5, "fault_reason": 0,
                                   "watchdog_missed": 0, "battery_mv": 12000})
        if state["end"] is None and t >= walk_end + 0.9:
            state["end"] = (d.qpos[0], d.qpos[1], rpy(d)[2])
        return q

    # true foot events and first leg motion, every physics step (sim time since the policy start)
    settle = 0.5
    sensors.next_q = sensors.next_poll = settle      # first reads when the policy starts, no catch-up burst
    events, down = [], np.zeros(6, bool)

    def on_step(d):
        t = d.time - settle
        if t < 0:
            return
        F = sensors.foot_force(d)
        for i in range(6):
            if not down[i] and F[i] > F_DOWN:
                down[i] = True
                events.append((t, i, "down"))
            elif down[i] and F[i] < F_UP:
                down[i] = False
                events.append((t, i, "up"))
        if state["q0"] is None:
            state["q0"] = d.qpos[7:].copy()
        elif state["onset"] is None and np.max(np.abs(d.qpos[7:] - state["q0"])) > np.deg2rad(0.5):
            state["onset"] = t

    res = rollout(m, policy, settle + walk_end + 1.0, settle=settle, on_step=on_step, fall_z=None)
    frame = lambda t: VIDEO_OFFSET + int(math.ceil(t * fps - 1e-9))  # noqa: E731
    events = debounce(events)
    with (out / "video_events.csv").open("w") as f:
        f.write("frame,leg,event\n")
        for t, i, e in events:
            if t > 0.05:                                 # initial contacts are not events
                f.write(f"{frame(t)},{i + 1},{e}\n")
    (out / "telemetry.jsonl").write_text("\n".join(lines) + "\n")
    (out / "events.jsonl").write_text("")
    (out / "session.json").write_text(json.dumps({"session_id": out.name, "robot_name": "hexapod-sim",
                                                  "notes": f"sim dry run, twist {list(twist)}"}, indent=2))
    x0, y0, a0 = state["start"]
    x1, y1, a1 = state["end"] if state["end"] is not None else (res["x"], res["y"], a0)
    c, s = math.cos(a0), math.sin(a0)
    dx, dy = x1 - x0, y1 - y0
    truth = {"fps": fps, "sync": [{"frame": frame(state["onset"]), "what": "first leg motion"}],
             "end_in_start_frame": [c * dx + s * dy, -s * dx + c * dy,
                                    math.degrees(math.atan2(math.sin(a1 - a0), math.cos(a1 - a0)))],
             "twist": list(twist), "seconds": seconds, "stride": stride, "step_height": step_height,
             "speed_x255": speed_x255, "fell": bool(res["fell"])}
    (out / "truth.json").write_text(json.dumps(truth, indent=2))
    return truth


def main() -> None:
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", type=Path, default=ROOT / "runs" / "fake_session")
    ap.add_argument("--twist", type=float, nargs=3, default=(0.5, 0.0, 0.0), metavar=("VX", "VY", "WZ"),
                    help="normalised [-1, 1]: forward, left, yaw CCW")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--speed", type=int, default=128, help="firmware speed setting 0..255 (128: 80 ms steps)")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    t = record(a.out, tuple(a.twist), a.seconds, speed_x255=a.speed, seed=a.seed)
    print(f"wrote {a.out}: end {t['end_in_start_frame']}")


if __name__ == "__main__":
    main()
