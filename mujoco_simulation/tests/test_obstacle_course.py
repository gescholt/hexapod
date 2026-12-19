"""Obstacle course: each controller has to get across each terrain world, over it, not round it.

Each case walks straight at 0.05 m/s until the hub is 0.3 m past the last feature, without
straying more than 0.3 m off its line (analysis/terrain_walk.py's rules). Controllers:
blind (open-loop teleop gait, the baseline), planned (step executor + footholds from the
true terrain and pose) and camera (the same planner on the head depth camera's map with
memory, noisy depth, true pose), odom_imu (camera map built and used with the robot's own
leg-odometry pose, roll and pitch from a biased IMU: nothing from the simulator's truth).
"odom" without the IMU is left out: its tilt random-walks and runs away on stairs. Known failures are xfail(strict=True): when a controller starts
crossing one, the suite says so and the entry must come off. Add a case for every terrain
demo.

Not here: "contact" (executor with default footholds). With nothing holding its heading,
small changes flip whether it drifts off its line on stones, rubble and stairs, so a strict
test would flip with every tweak; analysis/terrain_walk.py reports it.
"""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from analysis.terrain_walk import evaluate  # noqa: E402
from sim.runner import run_many  # noqa: E402
from sim.scene import Scene  # noqa: E402

VX = 0.05
MAX_TILT_DEG = 15.0
CONTROLLERS = ("blind", "planned", "camera", "odom_imu")
CASES = [("slats", 0), ("rough", 0), ("rough", 1), ("rubble", 0), ("rubble", 1), ("stairs", 0), ("ramp", 0),
         ("stones", 0), ("stones", 1), ("stones", 2), ("stones_hard", 0), ("stones_hard", 1), ("stones_hard", 2)]
DRIFTS_OFF = "slips off block edges and wanders off its line"
KNOWN_FAILS = {
    **{("blind", "stones", s): DRIFTS_OFF for s in (1, 2)},
    **{("blind", "stones_hard", s): DRIFTS_OFF for s in (0, 1, 2)},   # seed 0: 0.33 m off at the goal
}


@pytest.fixture(scope="module")
def results():
    jobs = [(Scene(world=w, seed=s), VX, c) for c in CONTROLLERS for w, s in CASES]
    return {(r["controller"], r["world"], r["seed"]): r for r in run_many(evaluate, jobs, chunksize=1)}


def _params():
    for c in CONTROLLERS:
        for w, s in CASES:
            why = KNOWN_FAILS.get((c, w, s))
            marks = [pytest.mark.xfail(strict=True, reason=why)] if why else []
            yield pytest.param(c, w, s, marks=marks, id=f"{c}-{w}-{s}")


@pytest.mark.parametrize("controller,world,seed", list(_params()))
def test_crosses(results, controller, world, seed):
    r = results[(controller, world, seed)]
    assert r["outcome"] == "crossed", \
        f"{controller} on {world} seed {seed}: {r['outcome']} at x {r['x']} of {r['goal']} m, drift {r['drift']} m"
    assert r["max_tilt"] < MAX_TILT_DEG
