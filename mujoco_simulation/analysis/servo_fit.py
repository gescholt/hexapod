"""Servo model fit from a step response: a dry run on synthetic logs.

    uv run python analysis/servo_fit.py            # fit table + results/servo_fit.png
    uv run python analysis/servo_fit.py --seeds 2  # quicker (each fit ~45 s on 24 cores)

The sim's servo model is a position servo with stiffness kp (N*m/rad), joint damping
(N*m*s/rad, stands in for back-EMF), rotor armature and a stall-torque clamp. Every gait
conclusion so far hinges on kp and damping, which are guesses (params.yaml `servo`).

This script plays the experiment we ask the builder for (hex-3hv.10): robot on a stand,
leg 1 in the air, goal steps of 10, 30 and 60 deg on the femur and the knee, present
position logged. It makes that log in sim with known "true" values, degrades it like the
real one (4096-tick quantisation, +-1 tick noise, a calibration offset, a command delay,
a sample rate) and fits kp, damping, armature, offset and delay back by simulating the
same steps (global search, then least squares).

Sample rates compared:
  50 Hz  - the stock firmware: dxlTask reads all present positions every 20 ms
           (period_ms::kDxl in their task_config.h); load and velocity are read one
           servo per cycle, i.e. each servo every 0.36 s, too slow to use here.
  500 Hz - a bench capture reading one servo as fast as the bus allows.
The last case adds Coulomb friction to the truth that the fitted model does not have,
to see how a model mismatch shows up.
"""
from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np
import yaml
from scipy.optimize import differential_evolution, least_squares

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
P = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
SV = P["servo"]

DT = 0.001                       # sim step for the rig, s
HOLD, STEP_T = 0.15, 0.60        # settle before the step, then log this long, s
TICK = 2 * np.pi / 4096          # MX-28 position resolution, rad
JOINTS = ("leg_1_femur_joint", "leg_1_tibia_joint")
AMPS_DEG = (10, 30, 60)          # goal steps; femur steps lift the foot, knee steps fold it in
NAMES = ("kp", "damping", "armature", "offset_deg", "delay_ms")


@dataclass(frozen=True)
class Servo:
    kp: float
    damping: float
    armature: float
    offset: float = 0.0          # rad, constant calibration error in the reading
    delay: float = 0.0           # s, from the goal being decided to the servo acting on it
    friction: float = 0.0        # N*m Coulomb friction (truth only: the fit has none)

    def vec(self) -> np.ndarray:
        return np.array([self.kp, self.damping, self.armature, np.degrees(self.offset), 1000 * self.delay])


def rig() -> mujoco.MjModel:
    """The robot on a stand: hub welded to the world, feet 0.25 m off the floor."""
    spec = mujoco.MjSpec.from_file(str(ROOT / "model" / "hexapod.xml"))
    spec.delete(spec.joint("root"))
    for k in list(spec.keys):
        spec.delete(k)
    for leg in range(2, 7):                          # only leg 1 moves: drop the rest (speed)
        for x in [*spec.actuators, *spec.sensors]:
            if x.name.startswith(f"leg_{leg}_") or x.name.endswith(f"foot{leg - 1}"):
                spec.delete(x)
        spec.delete(spec.body(f"leg_{leg}_coxa"))
    spec.body("hub").pos = [0, 0, 0.25 + P["stance"]["body_height"]]
    spec.option.timestep = DT
    return spec.compile()


_M: mujoco.MjModel | None = None


def model() -> mujoco.MjModel:
    global _M
    if _M is None:
        _M = rig()
    return _M


CMD_DT = 0.02                    # the firmware writes goals at 50 Hz (dxlTask, period_ms::kDxl)
CHIRP = dict(amp_deg=6.0, f0=0.5, f1=4.0, seconds=3.0)   # sine sweep on the goal


@dataclass(frozen=True)
class Experiment:
    joint: str
    kind: str                    # "step" or "chirp"
    amp: float                   # rad
    seconds: float

    def goals(self) -> np.ndarray:
        """Goal written at each 50 Hz command tick (piecewise constant, from rest at 0)."""
        c = np.arange(0, self.seconds + CMD_DT, CMD_DT)
        if self.kind == "step":
            return np.full(c.size, self.amp)
        f0, f1, T = CHIRP["f0"], CHIRP["f1"], CHIRP["seconds"]
        return self.amp * np.sin(2 * np.pi * (f0 * c + (f1 - f0) * c ** 2 / (2 * T)))


def response(s: Servo, ex: Experiment, t_meas: np.ndarray) -> np.ndarray:
    """True joint angle (no offset) at times t_meas after the first goal, from rest at q = 0.
    Each sim step applies the mean of the delayed, piecewise-constant goal over that step,
    so the response is smooth in the delay (no grid search needed)."""
    m = model()
    j = m.joint(ex.joint).id
    a = m.actuator(ex.joint.removesuffix("_joint")).id
    adr = m.jnt_qposadr[j]
    dof = m.jnt_dofadr[j]
    m.actuator_gainprm[a, 0] = s.kp
    m.actuator_biasprm[a, 1] = -s.kp
    m.dof_damping[dof] = s.damping
    m.dof_armature[dof] = s.armature
    m.dof_frictionloss[dof] = s.friction
    d = mujoco.MjData(m)
    d.ctrl[:] = 0.0
    for _ in range(int(round(HOLD / DT))):
        mujoco.mj_step(m, d)
    g = ex.goals()
    knots = np.arange(g.size + 1) * CMD_DT
    G = np.concatenate([[0.0], np.cumsum(g) * CMD_DT])               # integral of the goal
    n = int(np.ceil((t_meas.max() + DT) / DT)) + 1
    edges = np.arange(n + 1) * DT - s.delay
    ctrl = np.diff(np.interp(edges, knots, G, left=0.0, right=G[-1])) / DT
    ts, qs = np.arange(n) * DT, np.empty(n)
    for k in range(n):
        qs[k] = d.qpos[adr]
        d.ctrl[a] = ctrl[k]
        mujoco.mj_step(m, d)
    return np.interp(t_meas, ts, qs)


def experiments(sweep: bool = True) -> list[Experiment]:
    ex = [Experiment(j, "step", np.radians(a), STEP_T) for j in JOINTS for a in AMPS_DEG]
    if sweep:
        ex += [Experiment(j, "chirp", np.radians(CHIRP["amp_deg"]), CHIRP["seconds"]) for j in JOINTS]
    return ex


def make_log(truth: Servo, rate: float, seed: int, sweep: bool = True) -> list[tuple[Experiment, np.ndarray, np.ndarray]]:
    """Synthetic log per experiment: (experiment, sample times, reading in rad)."""
    rng = np.random.default_rng(seed)
    out = []
    for ex in experiments(sweep):
        t = np.arange(rng.uniform(0, 1 / rate), ex.seconds, 1 / rate)   # unknown sample phase
        q = response(truth, ex, t) + truth.offset
        reading = np.round(q / TICK + rng.integers(-1, 2, t.size)) * TICK
        out.append((ex, t, reading))
    return out


def unpack(x: np.ndarray) -> Servo:
    return Servo(kp=np.exp(x[0]), damping=np.exp(x[1]), armature=np.exp(x[2]), offset=np.radians(x[3]),
                 delay=x[4] / 1000)


def residuals(x: np.ndarray, log) -> np.ndarray:
    s = unpack(x)
    return np.concatenate([(response(s, ex, t) + s.offset - r) / TICK for ex, t, r in log])


# Fit variables: log kp, log damping, log armature (positive, scale-free), offset deg, delay ms.
X0 = np.array([np.log(SV["kp"]), np.log(SV["damping"]), np.log(SV["armature"]), 0.0, 5.0])
LO = np.array([np.log(2.0), np.log(0.02), np.log(1e-4), -10.0, 0.0])
HI = np.array([np.log(300.0), np.log(3.0), np.log(0.05), 10.0, 60.0])


def _cost(x: np.ndarray, log) -> float:
    return float(np.sum(residuals(x, log) ** 2))


def fit(log, workers=1) -> tuple[Servo, float]:
    """Delay and stiffness both show up as lag, and armature barely shows, so the error
    surface has narrow curved valleys where gradient fits stall. A global search
    (differential evolution, no gradients) inside the bounds, then a least-squares polish."""
    r = differential_evolution(_cost, list(zip(LO, HI)), args=(log,), seed=0, popsize=12, tol=1e-7,
                               maxiter=300, polish=False, workers=workers, updating="deferred" if workers != 1 else "immediate")
    r = least_squares(residuals, r.x, bounds=(LO, HI), args=(log,), x_scale=[1.0, 1.0, 1.0, 1.0, 5.0], max_nfev=200)
    return unpack(r.x), float(np.sqrt(np.mean(r.fun ** 2)))


def plot(truth: Servo, log, fitted: Servo, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    TEXT, TEXT2, GRID, SERIES = "#191919", "#666666", "#e6e6e6", "#257de0"
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.6), gridspec_kw=dict(width_ratios=[1, 1.6]))
    knee = [(ex, t, r) for ex, t, r in log if ex.joint == JOINTS[1]]
    for ax, kind in zip(axes, ("step", "chirp")):
        for ex, t, r in (k for k in knee if k[0].kind == kind):
            tt = np.linspace(0, ex.seconds, 1500)
            ax.plot(1000 * t, np.degrees(r), "o", ms=2.6, color=TEXT2, mfc="none", mew=0.7)
            ax.plot(1000 * tt, np.degrees(response(fitted, ex, tt) + fitted.offset), color=SERIES, lw=1.6)
            if kind == "chirp":
                ax.step(1000 * np.arange(ex.goals().size) * CMD_DT, np.degrees(ex.goals()), where="post",
                        color="#b8b8b8", lw=1, zorder=0)
        ax.grid(color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            ax.spines[sp].set_color(GRID)
        ax.tick_params(colors=TEXT2, labelsize=8)
        ax.set_xlabel("time after the first goal (ms)", color=TEXT2, fontsize=9)
    axes[0].set_title(f"Knee goal steps of {', '.join(str(a) for a in AMPS_DEG)}°", loc="left", fontsize=10, color=TEXT)
    axes[0].set_xlim(0, 300)
    axes[0].set_ylabel("knee reading (deg)", color=TEXT2, fontsize=9)
    axes[1].set_title(f"Knee sine sweep, ±{CHIRP['amp_deg']:.0f}°, {CHIRP['f0']}→{CHIRP['f1']:.0f} Hz (last second)",
                      loc="left", fontsize=10, color=TEXT)
    axes[1].set_xlim(1000 * (CHIRP["seconds"] - 1), 1000 * CHIRP["seconds"])
    axes[1].plot([], [], "o", ms=3, color=TEXT2, mfc="none", label="synthetic log, 50 Hz")
    axes[1].plot([], [], color=SERIES, lw=1.6, label="fitted servo model")
    axes[1].plot([], [], color="#b8b8b8", lw=1, label="goal written at 50 Hz")
    axes[1].legend(frameon=False, fontsize=8, loc="upper left", ncols=3, bbox_to_anchor=(0, -0.2))
    fig.suptitle("Servo model fitted from a 50 Hz position log (synthetic, known truth)", x=0.01, ha="left",
                 fontsize=11, color=TEXT)
    fig.text(0.01, 0.015, f"Truth: kp {truth.kp:g}, damping {truth.damping:g}, armature {truth.armature:g}, "
             f"offset {np.degrees(truth.offset):.1f}°, delay {1000 * truth.delay:.0f} ms.   "
             f"Fit: kp {fitted.kp:.1f}, damping {fitted.damping:.3f}, armature {fitted.armature:.4f}, "
             f"offset {np.degrees(fitted.offset):.2f}°, delay {1000 * fitted.delay:.1f} ms.",
             fontsize=7.5, color=TEXT2)
    fig.tight_layout(rect=(0, 0.04, 1, 0.94))
    fig.savefig(path, dpi=150)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", type=int, default=4, help="noise realisations per case")
    a = ap.parse_args()
    # A "true" servo deliberately away from our guesses, so the fit has to move.
    truth = Servo(kp=32.0, damping=0.55, armature=0.004, offset=np.radians(1.3), delay=0.012)
    rough = Servo(**{**truth.__dict__, "friction": 0.05})
    cases = [("50 Hz, steps only", 50, truth, False), ("50 Hz, steps + sine sweep", 50, truth, True),
             ("500 Hz, steps only", 500, truth, False), ("50 Hz, + sweep, truth has friction", 50, rough, True)]
    print(f"Truth  kp {truth.kp}  damping {truth.damping}  armature {truth.armature}  offset "
          f"{np.degrees(truth.offset):.1f} deg  delay {1000 * truth.delay:.0f} ms;  fit starts from params.yaml "
          f"(kp {SV['kp']}, damping {SV['damping']}, armature {SV['armature']})\n")
    print(f"{'case':36s} " + " ".join(f"{n:>16s}" for n in NAMES) + "   rms (ticks)")
    jobs = [(c, seed) for c in cases for seed in range(a.seeds)]
    with Pool() as pool:
        out = [fit(make_log(c[2], c[1], seed, c[3]), workers=pool.map) for c, seed in jobs]
    for c in cases:
        res = [o for (cc, _), o in zip(jobs, out) if cc is c]
        v = np.array([f.vec() for f, _ in res])
        cells = [f"{np.median(v[:, i]):.4g} ±{np.std(v[:, i]):.2g}" for i in range(len(NAMES))]
        print(f"{c[0]:36s} " + " ".join(f"{x:>16s}" for x in cells) + f"   {np.median([e for _, e in res]):.2f}")
    print("\n(median ± standard deviation over noise seeds; rms of 0.8 ticks is the noise floor)")
    first = next(o for (cc, s), o in zip(jobs, out) if cc is cases[1] and s == 0)
    plot(truth, make_log(truth, 50, 0, True), first[0], ROOT / "results" / "servo_fit.png")


if __name__ == "__main__":
    main()
