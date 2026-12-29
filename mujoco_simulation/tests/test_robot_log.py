"""Robot session tooling: firmware angle convention, the Python gait model, and the log
pipeline (sim session in the companion's format -> converter, check, odometry replay)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.kinematics import Geometry, leg_fk  # noqa: E402
from sim.firmware_gait import FirmwareGait, expected_twist, step_period  # noqa: E402
from tools import robot_log as rl  # noqa: E402


def _firmware_ik(p_mm, L=(52.0, 66.51, 117.16), home=(126.75, -131.73)):
    """The firmware's leg IK (gait/leg_ik.cpp: hip yaw + two-link planar, knee-out branch,
    angles relative to the centred-servo foot), written out from its description."""
    l1, l2, l3 = L

    def raw(x, y, z):
        r = np.hypot(x, y) - l1
        d = np.hypot(r, z)
        b = -np.arccos(np.clip((d * d - l2 * l2 - l3 * l3) / (2 * l2 * l3), -1, 1))
        f = np.arctan2(z, r) - np.arctan2(l3 * np.sin(b), l2 + l3 * np.cos(b))
        return np.array([np.arctan2(y, x), f, b])

    rest = raw(home[0], 0.0, home[1])
    a = raw(*p_mm)
    return np.array([a[0], a[1] - rest[1], a[2] - rest[2]])


def test_firmware_angles_are_ours():
    """joint_state angles map to our q with no sign flips or offsets."""
    g = Geometry.load()
    rng = np.random.default_rng(0)
    for _ in range(200):
        q = rng.uniform(-0.3, 0.3, 3)
        assert np.allclose(_firmware_ik(1000 * leg_fk(g, q)), q, atol=np.deg2rad(0.05))


def test_firmware_gait():
    assert [round(1e3 * step_period(s)) for s in (0, 128, 255)] == [120, 80, 80]   # servo-safe floor
    home = np.tile([0.2, 0.0, -0.13], (6, 1))
    gait = FirmwareGait(home)
    assert np.allclose(gait.feet(0.01, (0, 0, 0)), home) and gait.phase_t == 0.0   # clock stopped
    f = gait.feet(0.01, (1, 0, 0))
    assert f[:, 2].max() > home[0, 2]                     # some leg is swinging
    vx, vy, wz = expected_twist((0.5, 0, 0), 0.06, 0.08)
    assert np.isclose(vx, 0.09375) and vy == 0 and wz == 0


@pytest.fixture(scope="module")
def session(tmp_path_factory):
    from sim.robot_session import record
    out = tmp_path_factory.mktemp("fake_session")
    truth = record(out, twist=(0.5, 0.0, 0.0), seconds=5.0)
    return out, truth


def test_log_check_and_convert(session, tmp_path):
    out, truth = session
    assert not truth["fell"]
    s = rl.load(out)
    rep = rl.check(s)
    for name in ("joint_state", "servo_goals", "servo_status", "contact_state", "i2c_sensors_raw", "leg_state"):
        assert abs(rep["streams"][name]["hz"] - 50) < 0.5, name
    assert 20 <= rep["tracking"]["lag_ms"] <= 80
    # servo_status ticks and joint_state centidegrees describe the same angles
    t, q = rl.joints(s)
    sv = rl.servos(s)
    assert np.nanmax(np.abs(sv["position"] - q)) < np.deg2rad(0.1)
    n = rl.to_telemetry(s, tmp_path / "t.csv")
    assert n == len(t)
    head = (tmp_path / "t.csv").read_text().splitlines()[0].split(",")
    assert head[0] == "t" and "q_knee5" in head and "contact_5" in head


def test_odometry_replay(session):
    from analysis.robot_replay import replay
    out, truth = session
    r = replay(rl.load(out), mode="gait")
    dx, dy, dyaw = truth["end_in_start_frame"]
    err = np.hypot(r["end"][0] - dx, r["end"][1] - dy)
    assert dx > 0.4 and err < 0.08 * dx
    assert abs(r["end"][2] - dyaw) < 3.0
    assert json.loads((out / "truth.json").read_text())["sync"][0]["frame"] > 0


def test_empty_goal_frames_are_skipped(session):
    """The firmware sends an empty servo_goals frame when its goal lock is busy."""
    from analysis.robot_replay import replay
    out, _ = session
    s = rl.load(out)
    full = replay(s)["end"]
    rows = s.records["servo_goals"]
    s.records["servo_goals"] = [(t, h, {"goals": []} if k % 10 == 5 else d) for k, (t, h, d) in enumerate(rows)]
    t, q = rl.goals(s)
    assert len(t) < len(rows) and np.isfinite(q).all()
    assert np.allclose(replay(s)["end"][:2], full[:2], atol=0.02)
