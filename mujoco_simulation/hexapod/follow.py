"""Heading and line hold: pose feedback on top of a body velocity command.

    hold = LineHold()
    cmd_out = hold(cmd, (x, y, yaw))      # pose = the robot's own estimate (None: open loop)

While the command is straight (no turn rate), the robot holds the line through the pose
where that command started: heading error goes to the turn rate, sideways offset from the
line to a sideways speed (a hexapod can strafe, so the heading is not spent on it). The
speed along the line is the command's. A turn command, a stop or a new command drops the
reference; the next straight command starts a new line from wherever the robot is then.

Without it the step executor walks open loop: its odometry is its own commands, so a
slipping foot or uneven ground turns the robot unseen (every remaining terrain-walk
failure was off course, not a fall). The pose has to come from something that sees the
turn (IMU gyro, EKF); leg odometry alone drifts in yaw. The first piece of the path
follower (a path is a sequence of such lines). No I/O, no MuJoCo.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent


@dataclass(frozen=True)
class HoldConfig:
    k_heading: float = 1.0       # 1/s: turn rate per rad of heading error
    k_cross: float = 0.5         # 1/s: sideways speed per m off the line
    max_wz: float = 0.3          # rad/s, largest correction turn rate
    max_vy: float = 0.03         # m/s, largest correction speed across the line
    enabled: bool = True

    @classmethod
    def load(cls, path: Path = ROOT / "config" / "control.yaml") -> "HoldConfig":
        c = yaml.safe_load(path.read_text()).get("line_hold", {})
        return cls(float(c.get("k_heading", 1.0)), float(c.get("k_cross", 0.5)),
                   float(c.get("max_wz", 0.3)), float(c.get("max_vy_mm_s", 30.0)) / 1000,
                   bool(c.get("enabled", True)))


def wrap(a: float) -> float:
    return float((a + np.pi) % (2 * np.pi) - np.pi)


class LineHold:
    def __init__(self, cfg: HoldConfig | None = None):
        self.cfg = cfg or HoldConfig.load()
        self.ref = None                  # (x0, y0, yaw0) where the current straight command began
        self.cmd = None
        self.err = (0.0, 0.0)            # last (cross-track m, heading rad) error, for display / logs

    def reset(self) -> None:
        self.ref, self.cmd, self.err = None, None, (0.0, 0.0)

    def __call__(self, cmd, pose) -> np.ndarray:
        """Body twist (vx, vy, wz) to send, given the requested one and the pose estimate
        (x, y, yaw) in any fixed frame (None = no estimate: cmd unchanged)."""
        cmd = np.asarray(cmd, float)
        straight = abs(cmd[2]) < 1e-9 and np.hypot(cmd[0], cmd[1]) > 1e-9
        if pose is None or not self.cfg.enabled or not straight:
            self.ref, self.cmd, self.err = None, None, (0.0, 0.0)
            return cmd
        x, y, yaw = (float(v) for v in pose)
        if self.ref is None or not np.allclose(cmd, self.cmd):
            self.ref, self.cmd = (x, y, yaw), cmd.copy()
        x0, y0, yaw0 = self.ref
        c = self.cfg
        travel = yaw0 + np.arctan2(cmd[1], cmd[0])                 # the line's direction (world)
        d = np.array([np.cos(travel), np.sin(travel)])
        n = np.array([-d[1], d[0]])
        e_y = float(np.dot([x - x0, y - y0], n))                     # + = left of the line
        e_psi = wrap(yaw - yaw0)
        self.err = (e_y, e_psi)
        v_world = np.hypot(cmd[0], cmd[1]) * d + np.clip(-c.k_cross * e_y, -c.max_vy, c.max_vy) * n
        cy, sy = np.cos(yaw), np.sin(yaw)
        v_body = np.array([cy * v_world[0] + sy * v_world[1], -sy * v_world[0] + cy * v_world[1]])
        wz = float(np.clip(-c.k_heading * e_psi, -c.max_wz, c.max_wz))
        return np.array([v_body[0], v_body[1], wz])
