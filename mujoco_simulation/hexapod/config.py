"""Controller settings from config/control.yaml (robot facts stay in model/params.yaml).

Fractions in the file are turned into metres here, using the stance in params.yaml.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
CONTROL = ROOT / "config" / "control.yaml"
PARAMS = ROOT / "model" / "params.yaml"


@dataclass(frozen=True)
class IKConfig:
    joint_limit_mode: str = "clamp"     # "clamp" or "raise"
    limit_margin: float = np.deg2rad(2.0)   # rad


@dataclass(frozen=True)
class PoseLimits:
    max_roll: float      # rad
    max_pitch: float
    max_yaw: float
    max_shift: float     # m, x and y
    height_min: float    # m
    height_max: float
    walking_frac: float  # pose limits x this while stepping
    rate: float          # rad/s
    shift_rate: float    # m/s


@dataclass(frozen=True)
class Control:
    ik: IKConfig
    pose: PoseLimits
    teleop: dict


def load_control(path: Path = CONTROL, params_path: Path = PARAMS) -> Control:
    c = yaml.safe_load(Path(path).read_text())
    from .kinematics import Geometry, stance_radius
    st = yaml.safe_load(Path(params_path).read_text())["stance"]
    r, h = stance_radius(Geometry.load(params_path), st["foot_reach"]), st["body_height"]
    ik = c["ik"]
    if ik["joint_limit_mode"] not in ("clamp", "raise"):
        raise ValueError(f"ik.joint_limit_mode must be clamp or raise, got {ik['joint_limit_mode']!r}")
    bp = c["body_pose"]
    return Control(
        ik=IKConfig(ik["joint_limit_mode"], np.deg2rad(ik["limit_margin_deg"])),
        pose=PoseLimits(
            max_roll=np.deg2rad(bp["max_roll_deg"]), max_pitch=np.deg2rad(bp["max_pitch_deg"]),
            max_yaw=np.deg2rad(bp["max_yaw_deg"]), max_shift=bp["max_shift_frac"] * r,
            height_min=bp["height_min_frac"] * h, height_max=bp["height_max_frac"] * h,
            walking_frac=bp["walking_pose_frac"],
            rate=np.deg2rad(bp["rate_deg_s"]), shift_rate=bp["shift_rate_frac_s"] * r),
        teleop=dict(c["teleop"]),
    )
