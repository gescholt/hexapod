"""Where runs execute, and how results are recorded: the one place to add compute.

    rows = run_many(evaluate, jobs)                 # all cores of this machine
    write_rows(ROOT / "results" / "x.csv", rows, meta={"grid": "..."})

Contract (keep it, and swapping the backend stays a change to this file only):
  - a job is plain picklable data (tuple or frozen dataclass, usually holding a sim.scene.Scene);
  - `evaluate(job) -> dict` is a top-level function, deterministic, with no shared state
    beyond per-process caches (sim.scene.model);
  - results are flat dicts of numbers/strings, written as CSV with a provenance sidecar.

Today the backend is a local process pool (24 cores; one rollout ~250x real time per core,
so 10^4 four-second runs take a few minutes). More compute later means a different backend
here: a cluster pool (Ray, Dask, SLURM array) for the same evaluate, or a batched GPU
simulator (MJX / MuJoCo Warp) that takes many jobs at once. The second needs the policy
written in an array language as well, so keep policies pure functions of (time, state)
with numpy math and no Python-side state that can't be batched.
"""
from __future__ import annotations

import csv
import hashlib
import json
import os
import subprocess
import time
from multiprocessing import Pool
from pathlib import Path
from typing import Any, Callable, Iterable

ROOT = Path(__file__).resolve().parent.parent


def run_many(evaluate: Callable[[Any], dict], jobs: Iterable, workers: int | None = None,
             chunksize: int = 4) -> list:
    """Evaluate every job, in order. workers=1 runs in this process (debugging, profiling)."""
    jobs = list(jobs)
    workers = workers or int(os.environ.get("HEXSIM_WORKERS", 0)) or os.cpu_count()
    if workers == 1 or len(jobs) == 1:
        return [evaluate(j) for j in jobs]
    with Pool(min(workers, len(jobs))) as pool:
        return pool.map(evaluate, jobs, chunksize=chunksize)


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()[:12] if path.exists() else "missing"


def provenance(**extra) -> dict:
    """Code and model versions a result came from."""
    def git(*a):
        try:
            return subprocess.run(["git", *a], cwd=ROOT, capture_output=True, text=True, timeout=10).stdout.strip()
        except OSError:
            return ""
    return {"commit": git("rev-parse", "--short", "HEAD"), "dirty": bool(git("status", "--porcelain", "--untracked-files=no")),
            "params_sha": _sha(ROOT / "model" / "params.yaml"), "model_sha": _sha(ROOT / "model" / "hexapod.xml"),
            "control_sha": _sha(ROOT / "config" / "control.yaml"),
            "written": time.strftime("%Y-%m-%d %H:%M:%S"), **extra}


def write_meta(path: Path, **extra) -> None:
    """Sidecar <name>.meta.json next to a result file."""
    path.with_suffix(".meta.json").write_text(json.dumps(provenance(**extra), indent=1) + "\n")


def write_rows(path: Path, rows: list[dict], keys: list[str] | None = None, **meta) -> None:
    """CSV (union of keys in first-seen order unless given) plus the provenance sidecar."""
    path.parent.mkdir(parents=True, exist_ok=True)
    if keys is None:
        keys = list(dict.fromkeys(k for r in rows for k in r))
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    write_meta(path, rows=len(rows), **meta)
