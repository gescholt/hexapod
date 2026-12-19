"""The sim stack: scenes are cached and carry their variants, rollouts are deterministic,
and the runner gives the same rows in parallel as in one process."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.teleop import TeleopController  # noqa: E402
from sim.rollout import rollout, standard_probes, teleop_policy  # noqa: E402
from sim.runner import run_many  # noqa: E402
from sim.scene import Scene, model  # noqa: E402


def test_scene_cache_and_variants():
    assert model(Scene()) is model(Scene())
    m = model(Scene(kp=40.0, damping=0.3))
    assert np.allclose(m.actuator_gainprm[:, 0], 40.0) and np.allclose(m.actuator_biasprm[:, 1], -40.0)
    assert np.allclose(m.dof_damping[6:], 0.3)
    assert not np.allclose(model(Scene()).actuator_gainprm[:, 0], 40.0)   # base model untouched


def walk(job):
    scene, vx = job
    r = rollout(model(scene), teleop_policy(TeleopController(), (vx, 0, 0)), 1.5, settle=0.0,
                t_meas=0.5, probes=standard_probes(2.5))
    return {k: float(r[k]) for k in ("x", "y", "peak", "tilt")}


def test_standing_and_walking():
    stand, fwd = walk((Scene(), 0.0)), walk((Scene(), 0.1))
    assert abs(stand["x"]) < 0.005 and stand["tilt"] < 1.0
    assert fwd["x"] > 0.03


def test_runner_parallel_matches_serial():
    jobs = [(Scene(), 0.1), (Scene(world="slats"), 0.1)]
    assert run_many(walk, jobs, workers=1) == run_many(walk, jobs, workers=2)


def test_first_policy_call_sees_the_standing_robot():
    """With settle=0 the policy runs before the first physics step: body poses (camera
    frames) and sensors must already be computed, not zeros (the first camera frame was
    once rendered from the world origin)."""
    m = model(Scene())
    seen = []

    def policy(t, d):
        seen.append(float(d.xpos[m.body("hub").id][2]))
        return d.qpos[7:].copy()
    rollout(m, policy, 0.02, settle=0.0)
    assert seen[0] > 0.1
