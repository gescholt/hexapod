"""The builder's firmware tripod in our MuJoCo model: speed, torque and stability.

    uv run python analysis/firmware_tripod.py                         # firmware path, 30 mm step
    uv run python analysis/firmware_tripod.py --path cosine --step-height 20

Re-implements the foot targets of the HexNav firmware gait engine (Mark III tripod,
firmware/openrb150/src/gait/gait_engine.cpp at the commit in params.yaml; the keyframe
code lives in sim/firmware_gait.py, with the twist-driven version):
  - 8 keyframes per cycle, one per step period (60-120 ms; 80 ms at the neutral speed
    setting), linear interpolation between keyframes;
  - relative keyframe r = (step + 8 - origin[leg]) % 8 with origin {5,1,5,1,5,1};
    r = 0 top of swing (lift 1, longitudinal 0), r = 1 (lift 0.5, +0.5), r = 2..6 on the
    ground sweeping +0.5 -> -0.5 stride, r = 7 (lift 0.5, -0.5);
  - foot = home + vx * stride * longitudinal, z = home + step_height * lift.
So a foot sweeps one stride in 4 step periods: v = vx * stride / (4 * step_period).

Each setting is simulated like analysis/gait_table.py simulates a candidate (same
control rate, settle time, steady-state window, torque and margin measures), with our
IK (joint limits clamped) standing in for the firmware's identical-geometry IK.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from analysis.gait_table import MAX_TILT_DEG, TORQUE_HEADROOM  # noqa: E402
from hexapod.kinematics import Geometry, solve_ik, stance_feet  # noqa: E402
from sim.rollout import CTRL_HZ, SETTLE, rollout, standard_probes  # noqa: E402
from sim.scene import Scene, model  # noqa: E402
from sim.firmware_gait import PATHS, STEPS, leg_state  # noqa: E402

P = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
G = Geometry.load()
TAU_LIM = P["servo"]["torque_limit"]


def feet_at(t: float, tau: float, stride: float, step_h: float, home: np.ndarray, vx: float = 1.0,
            path: str = "firmware") -> np.ndarray:
    """Body-frame foot targets at time t (firmware update(), walking along body +x)."""
    out = home.copy()
    for leg in range(G.n_legs):
        lon, lift = leg_state(leg, t, tau, path)
        out[leg, 0] += vx * stride * lon
        out[leg, 2] += step_h * lift
    return out


class FirmwarePolicy:
    """Firmware foot targets -> our IK (clamped). Records commanded joints from t_rec on
    (for joint speed) and how many ticks hit a joint limit."""
    def __init__(self, tau, stride, step_h, path, t_rec):
        self.args, self.path, self.t_rec = (tau, stride, step_h), path, t_rec
        self.home = stance_feet(G, P["stance"]["foot_reach"], P["stance"]["body_height"])
        self.qs, self.clamps = [], 0

    def __call__(self, t, d):
        res = solve_ik(G, feet_at(t, *self.args, self.home, path=self.path), mode="clamp")
        self.clamps += int(res.clamped.any())
        if t + SETTLE >= self.t_rec:
            self.qs.append(res.q.ravel().copy())
        return res.q


def run(tau: float, stride: float, step_h: float = 0.030, seconds: float = 4.0,
        scene: Scene = Scene(), path: str = "firmware") -> dict:
    """One firmware setting on `scene` (servo variants: Scene(kp=..., damping=...))."""
    period = STEPS * tau
    t_end = SETTLE + max(seconds, 4 * period)
    t_meas = t_end - 2 * period
    pol = FirmwarePolicy(tau, stride, step_h, path, t_meas)
    res = rollout(model(scene), pol, t_end, t_meas=t_meas, probes=standard_probes(TAU_LIM))
    if res["fell"]:
        return {"fell": True}
    qs = np.array(pol.qs)
    res.update(v_cmd=stride / (4 * tau), clamps=pol.clamps,
               dq=np.abs(np.diff(qs, axis=0)).max() * CTRL_HZ if len(qs) > 1 else np.nan)
    return res


def main() -> None:
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--path", choices=PATHS, default="firmware", help="swing shape (default: the firmware's keyframes)")
    ap.add_argument("--step-height", type=float, default=30.0, help="mm (firmware default 30)")
    a = ap.parse_args()
    cap = TORQUE_HEADROOM * TAU_LIM
    print(f"HexNav firmware tripod in MuJoCo, path {a.path}, step height {a.step_height:.0f} mm; servo stall "
          f"{TAU_LIM} N*m, our cap {cap:.2f} N*m, servo speed {P['servo']['max_speed']} rad/s\n")
    print(" step  stride  v_cmd  v_sim | peak  p95  at-stall | coxa femur tibia | joint speed | tilt margin p5")
    print("  ms     mm    m/s    m/s  |  N*m  N*m   % time  |      peak N*m     |    rad/s    |  deg    mm")
    for tau_ms in (120, 80, 60):
        for stride_mm in (40, 60, 80):
            r = run(tau_ms / 1000, stride_mm / 1000, step_h=a.step_height / 1000, path=a.path)
            if r["fell"]:
                print(f" {tau_ms:4d}  {stride_mm:5d}   fell")
                continue
            c, f_, t_ = r["by_joint"]
            flag = "  <- firmware default" if (tau_ms, stride_mm) == (80, 60) else ""
            print(f" {tau_ms:4d}  {stride_mm:5d}  {r['v_cmd']:.3f}  {r['v_sim']:.3f} | {r['peak']:.2f} {r['p95']:.2f}  {100 * r['sat']:5.1f}   | "
                  f"{c:.2f} {f_:5.2f} {t_:5.2f}   |    {r['dq']:5.2f}    | {r['tilt']:4.1f} {1000 * r['margin_p5']:6.1f}{flag}")
    print(f"\nPass rules from the gait table: peak <= {cap:.2f} N*m, joint speed <= {P['servo']['max_speed']} rad/s, "
          f"tilt < {MAX_TILT_DEG} deg, v_sim within 15% of v_cmd.")


if __name__ == "__main__":
    main()
