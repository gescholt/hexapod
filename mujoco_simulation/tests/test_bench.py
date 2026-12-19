"""Benchmark runner (analysis/bench.py): tiers, metrics, variants and targets. No camera
controllers here (they render; see test_calib.py for why that stays out of this process)."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from analysis.bench import (B2_VARIANTS, B3_VARIANTS, SPLITS, TIERS, Job, evaluate, jobs_for,  # noqa: E402
                            scaled_params, summarise)
from sim.scene import Scene, model  # noqa: E402


def test_b0_forward_tracks_command():
    r = evaluate(Job("B0", Scene(), "contact", (0.05, 0.0, 0.0), "fwd_0.05"))
    assert r["outcome"] == "tracked"
    assert abs(r["vx_body"] - 0.05) < 0.003 and abs(r["vy_body"]) < 0.003 and abs(r["wz_body"]) < 0.01
    assert r["margin_p5"] > 0.03 and r["max_tilt"] < 5


def test_b0_turn_measured_in_body_frame():
    r = evaluate(Job("B0", Scene(), "blind", (0.0, 0.0, 0.3), "turn_0.3"))
    assert abs(r["wz_body"] - 0.3) < 0.03 and np.hypot(r["vx_body"], r["vy_body"]) < 0.01


def test_b1_row_has_terrain_metrics():
    r = evaluate(Job("B1", Scene(world="slats", seed=0), "planned", (0.1, 0.0, 0.0)))
    assert r["outcome"] == "crossed"
    for k in ("drift", "max_tilt", "margin_p5", "sat", "planned", "ik_misses", "held", "land_abs"):
        assert k in r


def test_job_sizes_and_split():
    smoke = {t: len(jobs_for(t, "smoke")) for t in TIERS}
    assert all(n <= 24 for n in smoke.values()), smoke
    full = jobs_for("B1", "full")
    assert {j.scene.seed for j in full} == set(SPLITS["test"])
    assert {j.scene.seed for j in jobs_for("B1", "full", "dev")} == set(SPLITS["dev"])
    assert set(SPLITS["dev"]).isdisjoint(SPLITS["test"])
    assert {j.variant for j in jobs_for("B2", "full")} == set(B2_VARIANTS)
    b3 = jobs_for("B3", "full")
    assert {j.variant for j in b3} == set(B3_VARIANTS) and len(B3_VARIANTS) == 17
    assert any(j.scene.kp == 10.0 and j.scene.damping == 0.55 for j in b3)


def test_variants_change_the_model():
    base, slick = model(Scene(world="stones")), model(Scene(world="stones", friction=0.5))
    feet = [i for i in range(slick.ngeom) if slick.geom_bodyid[i] != 0 and slick.geom_contype[i]]
    # contacts take the larger friction unless a geom has priority: the robot's must win
    assert np.all(slick.geom_friction[feet, 0] == 0.5) and np.all(slick.geom_priority[feet] > 0)
    heavy = model(Scene(world="stones", extra_mass=1.0))
    assert np.isclose(heavy.body_subtreemass[1], base.body_subtreemass[1] + 1.0)
    p = scaled_params({"imu.gyro_bias_dps": 2.0, "depth.sigma_k": 2.0})
    q = scaled_params({})
    assert p["sensors"]["imu"]["gyro_bias_dps"] == 2 * q["sensors"]["imu"]["gyro_bias_dps"]
    assert p["sensors"]["depth"]["sigma_k"] == 2 * q["sensors"]["depth"]["sigma_k"]


def test_summary_against_targets():
    def row(c, vx, out, seed):
        return {"tier": "B1", "controller": c, "world": "stones", "seed": seed, "variant": "nominal", "vx": vx,
                "outcome": out, "max_tilt": 3.0, "margin_p5": 0.02, "sat": 0.1}
    rows = ([row("ekf", 0.15, "crossed", s) for s in range(19)] + [row("ekf", 0.15, "stuck", 19)]
            + [row("ekf", 0.1, "crossed", s) for s in range(19)] + [row("ekf", 0.1, "stuck", 19)]
            + [row("blind", 0.1, "stuck", s) for s in range(3)])
    lines = {(ln["controller"], ln["vx"]): ln for ln in summarise("B1", rows)}
    assert lines[("ekf", 0.15)]["pass"] is True            # 95% at 0.15
    assert lines[("ekf", 0.1)]["pass"] is False            # all at 0.1
    assert lines[("blind", 0.1)]["pass"] is None           # baseline, no target
    assert "stones/19:stuck" in lines[("ekf", 0.1)]["fails"]
