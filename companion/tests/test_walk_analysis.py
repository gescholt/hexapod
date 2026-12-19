"""Walking-session analysis on a synthetic walk with known truth (see walk_fixtures).

Covers the firmware-mirror leg kinematics, the walk report (rates, clocks, servo
lag, contact shares, loads), leg odometry against the true displacement, contact
timing against true foot events, and the ``hexapod-cli analyze`` commands.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from typer.testing import CliRunner

import cli
from data.contact_timing import analyse_contact_timing, read_video_events
from data.leg_kinematics import LegKinematics
from data.leg_odometry import compare_to_truth, replay_odometry
from data.walk_analysis import WalkSeries, build_walk_report, render_walk_report

from . import walk_fixtures as wf

runner = CliRunner()


@pytest.fixture(scope="module")
def walk(tmp_path_factory):
    out = tmp_path_factory.mktemp("walk")
    replay, truth = wf.build_walk_session(out)
    return replay, truth, WalkSeries.from_replay(replay), out


# --- leg kinematics ---------------------------------------------------------


def test_home_pose_is_the_documented_centred_servo_foot():
    kin = LegKinematics()
    feet = kin.home_feet()
    assert np.allclose(feet[:, 2], -131.73, atol=1e-6)
    reach = np.hypot(*(feet[:, :2] - kin.hip_xy).T)
    assert np.allclose(reach, 126.75, atol=1e-6)  # radial distance from each hip
    # Leg 1 rear-left, counter-clockwise: x right, y forward in frame B.
    assert feet[0, 0] < 0 and feet[0, 1] < 0
    assert feet[2, 0] > 0 and abs(feet[2, 1]) < 1e-6


def test_body_frame_ik_inverts_fk():
    kin = LegKinematics()
    rng = np.random.default_rng(1)
    q = np.column_stack(
        [
            rng.uniform(-0.5, 0.5, 6),
            rng.uniform(-0.5, 0.5, 6),
            rng.uniform(-0.6, 0.3, 6),
        ]
    )
    feet = kin.feet(q)
    back = np.array([kin.angles_for_body(i, feet[i]) for i in range(6)])
    assert np.abs(back - q).max() < 1e-9


# --- walk report --------------------------------------------------------------


def test_walk_report_recovers_rates_clock_lag_and_loads(walk):
    replay, truth, series, _ = walk
    rep = build_walk_report(replay, series)
    hz = {name: e["hz"] for name, e in rep["streams"].items()}
    assert hz["joint_state"] == pytest.approx(50.0, rel=0.01)
    assert hz["servo_goals"] == pytest.approx(50.0, rel=0.01)
    assert hz["contact_state"] == pytest.approx(100.0, rel=0.01)
    assert hz["health"] == pytest.approx(10.0, rel=0.02)
    assert all(e["gaps"] == 0 for e in rep["streams"].values())
    assert rep["clock"]["drift_ppm"] == pytest.approx(truth.clock_ppm, abs=60)
    assert rep["tracking"]["lag_s"] == pytest.approx(truth.servo_lag_s, abs=0.005)
    assert rep["tracking"]["rms_deg"] < 0.1
    assert rep["motion"]["first_s"] == pytest.approx(
        truth.walk_start_s + truth.servo_lag_s, abs=0.02
    )
    assert rep["servo"]["load_p95_percent"] == pytest.approx(30.0)
    assert rep["battery_v"]["start"] == pytest.approx(12.0)
    assert rep["battery_v"]["min"] < 11.85
    assert set(rep["contact_share"]) >= {"AIR", "TOUCH", "LOADED", "RELEASE"}
    text = render_walk_report(rep)
    assert "joints follow goals 40 ms late" in text


# --- leg odometry ---------------------------------------------------------------


def test_gait_phase_odometry_tracks_the_true_displacement(walk):
    _, truth, series, _ = walk
    r = replay_odometry(series, mode="gait")
    c = compare_to_truth(r["end"], (truth.forward_mm, 0.0, 0.0))
    assert truth.forward_mm > 400
    assert c["err_share"] < 0.02
    assert abs(c["left_err_mm"]) < 5
    assert abs(c["yaw_err_deg"]) < 1.0
    assert r["lag_s"] == pytest.approx(truth.servo_lag_s, abs=0.005)


def test_late_contact_states_make_worse_odometry(walk):
    """Lift-off reads 100 ms late in the fixture, as the sim predicts for the robot:
    a lifting foot stays in the fit and drags the estimate."""
    _, truth, series, _ = walk
    gait = compare_to_truth(
        replay_odometry(series, mode="gait")["end"], (truth.forward_mm, 0, 0)
    )
    contact = compare_to_truth(
        replay_odometry(series, mode="contact")["end"], (truth.forward_mm, 0, 0)
    )
    assert contact["err_share"] > 5 * gait["err_share"]


# --- contact timing ---------------------------------------------------------------


def test_contact_timing_recovers_the_published_delays(walk):
    _, truth, series, out = walk
    video = out / "video_events.csv"
    t_sync = wf.video_events_csv(truth, video, sync_frame=500, fps=240.0)
    rows, s = analyse_contact_timing(
        series, read_video_events(video), [(500, t_sync)], 240.0
    )
    assert s["pre"] == 0
    assert len(rows) == len(truth.events)
    # Video frames round up to 1/240 s and states arrive in 10 ms samples.
    assert s["touch"]["median_ms"] == pytest.approx(1e3 * wf.TOUCH_DELAY_S, abs=10)
    assert s["loaded"]["median_ms"] == pytest.approx(1e3 * wf.LOADED_DELAY_S, abs=10)
    assert s["release"]["median_ms"] == pytest.approx(1e3 * wf.RELEASE_DELAY_S, abs=10)
    assert s["loaded"]["missed"] == 0 and s["release"]["missed"] == 0


def test_contact_timing_syncs_on_first_leg_motion(walk):
    _, truth, series, out = walk
    video = out / "video_events_auto.csv"
    t_sync = wf.video_events_csv(truth, video, sync_frame=500, fps=240.0)
    _, s = analyse_contact_timing(
        series, read_video_events(video), [(500, None)], 240.0
    )
    assert s["syncs"][0][1] == pytest.approx(t_sync, abs=0.02)
    assert s["loaded"]["median_ms"] == pytest.approx(1e3 * wf.LOADED_DELAY_S, abs=25)


def test_video_events_reject_bad_rows(tmp_path):
    bad = tmp_path / "bad.csv"
    bad.write_text("frame,leg,event\n10,7,down\n", encoding="utf-8")
    with pytest.raises(ValueError):
        read_video_events(bad)


# --- CLI -------------------------------------------------------------------------


def test_analyze_commands_run_on_a_recorded_walk(walk):
    replay, truth, _, out = walk
    result = runner.invoke(cli.app, ["analyze", "walk", str(replay.dir)])
    assert result.exit_code == 0, result.output
    assert "joints follow goals" in result.output

    result = runner.invoke(
        cli.app,
        [
            "analyze",
            "odometry",
            str(replay.dir),
            "--truth",
            f"{truth.forward_mm:.1f}",
            "0",
            "0",
        ],
    )
    assert result.exit_code == 0, result.output
    assert "% of the distance" in result.output

    video = out / "video_cli.csv"
    t_sync = wf.video_events_csv(truth, video)
    csv_out = out / "timing.csv"
    result = runner.invoke(
        cli.app,
        [
            "analyze",
            "contact-timing",
            str(replay.dir),
            "--video",
            str(video),
            "--sync",
            f"500:{t_sync:.4f}",
            "--out",
            str(csv_out),
        ],
    )
    assert result.exit_code == 0, result.output
    assert "touchdown -> LOADED" in result.output
    lines = csv_out.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 1 + len(truth.events)
    assert not math.isnan(float(lines[1].split(",")[3]))
