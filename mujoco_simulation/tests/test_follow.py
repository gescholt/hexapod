"""Line hold: heading error turns back, sideways offset strafes back, turning commands pass."""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.follow import HoldConfig, LineHold  # noqa: E402

CMD = (0.1, 0.0, 0.0)


def test_on_the_line_passes_the_command():
    h = LineHold(HoldConfig())
    assert np.allclose(h(CMD, (0.0, 0.0, 0.0)), CMD)
    assert np.allclose(h(CMD, (0.5, 0.0, 0.0)), CMD)        # further along: still on the line


def test_heading_error_turns_back_and_keeps_the_world_direction():
    h = LineHold(HoldConfig())
    h(CMD, (0.0, 0.0, 0.0))
    out = h(CMD, (0.2, 0.0, 0.1))                           # turned 0.1 rad left
    assert out[2] == pytest.approx(-0.1)
    # the body is turned, so going along world x needs a little body -y
    assert out[1] < 0 and np.hypot(out[0], out[1]) == pytest.approx(0.1)


def test_offset_strafes_back_capped():
    c = HoldConfig()
    h = LineHold(c)
    h(CMD, (0.0, 0.0, 0.0))
    out = h(CMD, (0.3, 0.02, 0.0))                          # 2 cm left of the line
    assert out[1] == pytest.approx(-c.k_cross * 0.02) and out[2] == 0
    out = h(CMD, (0.3, -0.5, 0.0))
    assert out[1] == pytest.approx(c.max_vy)


def test_turn_stop_and_new_command_reset_the_line():
    h = LineHold(HoldConfig())
    h(CMD, (0.0, 0.0, 0.0))
    assert np.allclose(h((0.0, 0.0, 0.4), (0.0, 0.0, 0.5)), (0.0, 0.0, 0.4))   # turning: untouched
    assert np.allclose(h(CMD, (0.0, 0.0, 0.5)), CMD)          # new line from the turned pose
    assert np.allclose(h((0.0, 0.05, 0.0), (0.1, 0.1, 0.5)), (0.0, 0.05, 0.0))  # new command, new line
    assert np.allclose(h(CMD, None), CMD)                     # no pose: open loop
    assert np.allclose(LineHold(HoldConfig(enabled=False))(CMD, (0, 1, 1)), CMD)


def test_closed_loop_converges():
    """Unicycle with a constant yaw disturbance (a slipping foot) and a lateral push."""
    h = LineHold(HoldConfig())
    x = y = yaw = 0.0
    dt = 0.02
    for k in range(int(30 / dt)):
        vx, vy, wz = h(CMD, (x, y, yaw))
        c, s = np.cos(yaw), np.sin(yaw)
        x += (c * vx - s * vy) * dt
        y += (s * vx + c * vy) * dt + (0.01 * dt if k * dt < 5 else 0.0)
        yaw += (wz + 0.05) * dt                               # 3 deg/s unseen turn
    e_y, e_psi = h.err
    assert abs(e_y) < 0.01 and abs(e_psi) < 0.06 and x > 2.5
