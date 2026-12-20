"""Touchdown offsets on the firmware gait (analysis/touchdown_offsets.py): the small-firmware
design for vision-placed feet must keep crossing what today's gait cannot."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from analysis.touchdown_offsets import HOME, OffsetPolicy, evaluate, swing_frac
from sim.scene import Scene


def test_swing_and_stance_split_the_cycle_evenly():
    fr = [swing_frac(r) for r in np.linspace(0, 8, 801, endpoint=False)]
    assert abs(sum(f is None for f in fr) / len(fr) - 0.5) < 0.01
    assert all(0.0 <= f <= 1.0 for f in fr if f is not None)


def test_no_offsets_on_flat_is_the_firmware_gait_at_the_commanded_speed():
    pol = OffsetPolicy(Scene(), 0.05, None)
    assert pol.planner is None
    r = evaluate((Scene(), 0.05, "fw"))
    assert r["outcome"] == "crossed" and abs(r["v_avg"] - 0.05) < 0.003
    assert HOME.shape == (6, 3)


def test_ground_offsets_cross_stones_where_the_plain_gait_gets_stuck():
    s = Scene(world="stones", seed=0)
    assert evaluate((s, 0.05, "fw"))["outcome"] != "crossed"
    r = evaluate((s, 0.05, "fw_apex"))
    assert r["outcome"] == "crossed" and r["planned"] > 0 and r["off_max_mm"] <= 50.0 + 1e-6


def test_own_pose_ekf_still_crosses_stones_and_tracks_on_flat():
    s = Scene(world="stones", seed=0)
    r = evaluate((s, 0.05, "cam_ekf"))
    assert r["outcome"] == "crossed"
    flat = evaluate((Scene(), 0.05, "cam_odom_imu"))
    assert flat["outcome"] == "crossed" and flat["pose_err_max_mm"] < 0.05 * 1000 * flat["x"]
