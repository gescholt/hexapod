"""Train a foothold policy with PPO in sim/env.py's FootholdEnv, then compare it with the
hand-written planner on terrain layouts it never trained on.

    uv run --group train python analysis/train_footholds.py --steps 1000000     # 16 workers, ~8 GB
    uv run --group train python analysis/train_footholds.py --eval runs/footholds_ppo.zip

Training starts at 0.05 m/s and each environment moves up a speed level (to 0.15) after
crossing and down after failing early (--no-curriculum: 0.15 from the start). Training
layouts are seeds 0..15 of the worlds; evaluation uses seeds 100..115, so a
crossing there means the policy learned to read terrain, not to remember 16 layouts.
Writes runs/footholds_ppo.zip and runs/footholds_ppo_log.csv (training curve).
CPU only: the networks are small (2 x 256) and the simulator is the cost.
"""
from __future__ import annotations

import os

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")      # 22 worker processes: one BLAS thread each, or they fight over the cores
import argparse
import csv
import sys
import time
from collections import Counter, deque
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

WORLDS = ("stones", "stones_hard")
TRAIN_SEEDS = tuple(range(16))
EVAL_SEEDS = tuple(range(100, 116))
SPEED = 0.15            # m/s: where the hand-written planner crosses half the stone runs
CURRICULUM = (0.05, 0.075, 0.1, 0.125, 0.15)    # m/s levels; evaluation is at SPEED


LAYOUTS = tuple((w, s) for w in WORLDS for s in TRAIN_SEEDS)


def make_env(rank: int, base: str, workers: int, curriculum: bool):
    """Worker `rank` walks only every workers-th layout: each compiled layout costs ~120 MB
    per process, and 22 workers holding all 32 filled 30 GB and swapped."""
    def f():
        import torch
        torch.set_num_threads(1)
        from sim.env import FootholdEnv
        mine = LAYOUTS[rank % len(LAYOUTS)::workers]
        env = FootholdEnv(speeds=(SPEED,), base=base, layouts=mine, curriculum=CURRICULUM if curriculum else None)
        env.reset(seed=rank)
        return env
    return f


def train(steps: int, workers: int, base: str, out: Path, curriculum: bool = True) -> None:
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

    class Outcomes(BaseCallback):
        """Rolling outcome rates of finished training episodes, logged to CSV."""
        def __init__(self, path: Path):
            super().__init__()
            self.recent, self.path, self.t0 = deque(maxlen=200), path, time.time()
            self.levels = deque(maxlen=200)
            self.f = path.open("w", newline="")
            self.w = csv.writer(self.f)
            self.w.writerow(["steps", "episodes", "crossed", "off_course", "fell", "stuck", "ep_reward", "wall_s",
                             "speed"])
            self.episodes, self.rewards = 0, deque(maxlen=200)

        def _on_step(self) -> bool:
            for info in self.locals["infos"]:
                if "outcome" in info:
                    self.recent.append(info["outcome"])
                    self.levels.append(info["vx"])
                    self.episodes += 1
                if "episode" in info:
                    self.rewards.append(info["episode"]["r"])
            return True

        def _on_rollout_end(self) -> None:
            if not self.recent:
                return
            c = Counter(self.recent)
            n = len(self.recent)
            row = [self.num_timesteps, self.episodes] + [round(c[k] / n, 3) for k in ("crossed", "off_course", "fell", "stuck")] \
                + [round(float(np.mean(self.rewards)), 1) if self.rewards else "", round(time.time() - self.t0),
                   round(float(np.mean(self.levels)), 3)]
            self.w.writerow(row)
            self.f.flush()
            print(f"{self.num_timesteps:>9d} steps  {self.episodes:>5d} episodes  crossed {row[2]:.0%}  "
                  f"off_course {row[3]:.0%}  stuck {row[5]:.0%}  reward {row[6]}  mean speed {row[8]}  {row[7]} s",
                  flush=True)

    venv = VecMonitor(SubprocVecEnv([make_env(i, base, workers, curriculum) for i in range(workers)]))
    model = PPO("MlpPolicy", venv, n_steps=256, batch_size=256 * workers // 4, n_epochs=5, learning_rate=3e-4,
                gamma=0.99, gae_lambda=0.95, ent_coef=0.0, clip_range=0.2,
                policy_kwargs=dict(net_arch=[256, 256], log_std_init=-1.0), seed=0, verbose=0, device="cpu")
    model.learn(total_timesteps=steps, callback=Outcomes(out.with_name(out.stem + "_log.csv")))
    model.save(out)
    venv.close()
    print(f"saved {out}")


def _eval_job(job):
    path, base, world, seed, deterministic = job
    import torch
    torch.set_num_threads(1)
    from sim.env import FootholdEnv
    env = FootholdEnv(worlds=WORLDS, seeds=EVAL_SEEDS, speeds=(SPEED,), base=base)
    obs, _ = env.reset(seed=seed, options={"world": world, "seed": seed})
    if path == "zero":
        act = lambda o: np.zeros(env.action_space.shape)
    else:
        from stable_baselines3 import PPO
        model = PPO.load(path, device="cpu")
        act = lambda o: model.predict(o, deterministic=deterministic)[0]
    R = 0.0
    while True:
        obs, r, term, trunc, info = env.step(act(obs))
        R += r
        if term or trunc:
            return {**info, "reward": round(R, 1), "policy": Path(path).stem if path != "zero" else f"zero ({base})"}


def evaluate(path: str, base: str, seeds=EVAL_SEEDS) -> list[dict]:
    from sim.runner import run_many
    rows = run_many(_eval_job, [(path, base, w, s, True) for w in WORLDS for s in seeds], workers=16, chunksize=2)
    for w in WORLDS:
        rs = [r for r in rows if r["world"] == w]
        c = Counter(r["outcome"] for r in rs)
        print(f"  {rows[0]['policy']:24s} {w:12s} crossed {c['crossed']:2d}/{len(rs)}  {dict(c)}")
    return rows


def planner_baseline(seeds=EVAL_SEEDS) -> None:
    """The hand-written planner on the same layouts and speed (analysis/terrain_walk.py)."""
    sys.path.insert(0, str(ROOT / "analysis"))
    from terrain_walk import evaluate as tw
    from sim.runner import run_many
    from sim.scene import Scene
    rows = run_many(tw, [(Scene(world=w, seed=s), SPEED, "planned") for w in WORLDS for s in seeds], workers=16,
                    chunksize=2)
    for w in WORLDS:
        rs = [r for r in rows if r["world"] == w]
        c = Counter(r["outcome"] for r in rs)
        print(f"  {'planner (hand-written)':24s} {w:12s} crossed {c['crossed']:2d}/{len(rs)}  {dict(c)}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--steps", type=int, default=1_000_000)
    ap.add_argument("--workers", type=int, default=16, help="16 = two layouts each, ~8 GB")
    ap.add_argument("--base", default="nominal", choices=("nominal", "planner"))
    ap.add_argument("--out", default=str(ROOT / "runs" / "footholds_ppo.zip"))
    ap.add_argument("--eval", help="skip training; evaluate this saved policy")
    ap.add_argument("--no-curriculum", action="store_true", help=f"train at {SPEED} m/s from the start")
    a = ap.parse_args()
    path = a.eval or a.out
    if not a.eval:
        train(a.steps, a.workers, a.base, Path(a.out), curriculum=not a.no_curriculum)
    print(f"held-out layouts (seeds {EVAL_SEEDS[0]}..{EVAL_SEEDS[-1]}) at {SPEED} m/s:")
    planner_baseline()
    evaluate("zero", a.base)
    evaluate(path, a.base)


if __name__ == "__main__":
    main()
