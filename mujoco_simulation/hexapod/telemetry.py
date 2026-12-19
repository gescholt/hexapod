"""One telemetry format for sim runs, robot logs and video-derived tracks.

CSV, one row per sample, SI units, angles in radians. Columns:
  t                      time, s
  x y z                  body position (world), m          (sim / video only)
  qw qx qy qz            body orientation quaternion        (sim / IMU)
  roll pitch yaw         same orientation as ZYX Euler angles
  q_<joint>              measured joint angle               (sim / servo feedback)
  cmd_<joint>            commanded joint angle
  tau_<joint>            joint torque or servo load          (sim / servo feedback)
  contact_<leg>          1 if foot is in contact, else 0     (sim / load threshold / video)
  tau_max                largest |tau_<joint>| in the row
Joints are named coxa<i>, femur<i>, knee<i>; legs 0..5 counter-clockwise from the first
mount angle in model/params.yaml. Missing sources leave the column empty.
"""
from __future__ import annotations

import csv
from pathlib import Path

import numpy as np

JOINTS = ("coxa", "femur", "knee")


def quat_to_rpy(q: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = q
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def columns(n_legs: int) -> list[str]:
    names = [f"{j}{i}" for i in range(n_legs) for j in JOINTS]
    return (["t", "x", "y", "z", "qw", "qx", "qy", "qz", "roll", "pitch", "yaw"]
            + [f"q_{n}" for n in names] + [f"cmd_{n}" for n in names]
            + [f"tau_{n}" for n in names] + [f"contact_{i}" for i in range(n_legs)] + ["tau_max"])


class TelemetryWriter:
    def __init__(self, path: Path, n_legs: int = 6):
        self.path = Path(path)
        self.cols = columns(n_legs)
        self._f = self.path.open("w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(self.cols)
        self._rows: list[list[float]] = []

    def write(self, t, base_pose, q, cmd, tau, contact) -> None:
        base_pose = np.asarray(base_pose)
        row = [t, *base_pose[:3], *base_pose[3:7], *quat_to_rpy(base_pose[3:7]),
               *q, *cmd, *tau, *np.asarray(contact, dtype=float), float(np.max(np.abs(tau)))]
        self._rows.append(row)
        self._w.writerow([f"{v:.6g}" for v in row])

    def rows_array(self) -> np.ndarray:
        return np.array(self._rows)

    def close(self) -> None:
        self._f.close()


def read(path: Path) -> tuple[list[str], np.ndarray]:
    with Path(path).open() as f:
        r = csv.reader(f)
        cols = next(r)
        data = np.array([[float(v) if v else np.nan for v in row] for row in r])
    return cols, data
