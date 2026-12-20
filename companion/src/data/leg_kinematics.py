"""Firmware leg kinematics in Python: joint angles <-> foot positions in body frame B.

Mirrors ``firmware/openrb150/src/gait/leg_ik.cpp`` (hip yaw + two-link planar arm,
offset so the centred-servo foot maps to all-zero angles) and the coxa-frame
placement in ``gait/body_ik.h``:

    c.xy = Rz(-(mount_yaw + 90deg)) * (p_B.xy - hip_xy)
    c.z = p_B.z - (mount_z + coxa_lift)

so ``joint_state`` / ``servo_goals`` angles (URDF-zero-relative, the firmware's IK
output) map to the foot tip the firmware meant. Geometry comes from a
:class:`hexapod_protocol.config.RobotConfig` (the robot's stored config, or
``default_robot_config()``, the measured CAD profile).

The URDF viewer's :class:`data.urdf_fk.UrdfForwardKinematics` stops at the tibia
link origin; walking analysis needs the foot tip, which is what the firmware
plans, so it uses this module. The ``leg_state`` stream does not help while
walking: it only carries maintenance SET_LEG_TARGET attempts, not gait targets.

numpy only, Qt-free.
"""

from __future__ import annotations

import math

import numpy as np
from hexapod_protocol import config as cfg

NUM_LEGS = 6


class LegKinematics:
    """Foot tip positions (mm, body frame B: x right, y forward, z up) from joint
    angles (rad, URDF-zero-relative, leg-major coxa/femur/tibia), and back."""

    def __init__(self, config: cfg.RobotConfig | None = None) -> None:
        config = config or cfg.default_robot_config()
        self.l1 = config.links.coxa_cmm / 100.0
        self.l2 = config.links.femur_cmm / 100.0
        self.l3 = config.links.tibia_cmm / 100.0
        home_r = config.geometry.home_radius_cmm / 100.0
        home_z = config.geometry.home_foot_z_cmm / 100.0
        lift = config.geometry.coxa_lift_cmm / 100.0
        self.hip_xy = np.array(
            [[leg.mount_x_dmm / 10.0, leg.mount_y_dmm / 10.0] for leg in config.legs]
        )
        self.hip_z = np.array([leg.mount_z_dmm / 10.0 + lift for leg in config.legs])
        # Coxa-frame radial +X sits at (mount_yaw + 90deg) in B.
        self.radial_yaw = np.array(
            [
                math.radians(leg.mount_yaw_cdeg / 100.0) + math.pi / 2
                for leg in config.legs
            ]
        )
        _, self.femur_rest, self.tibia_rest = self._solve_raw(home_r, 0.0, home_z)

    # --- single leg, coxa frame ----------------------------------------------

    def _solve_raw(self, x: float, y: float, z: float) -> tuple[float, float, float]:
        coxa = math.atan2(y, x)
        planar_r = math.hypot(x, y) - self.l1
        d = math.hypot(planar_r, z)
        cos_k = (d * d - self.l2**2 - self.l3**2) / (2.0 * self.l2 * self.l3)
        beta = -math.acos(min(1.0, max(-1.0, cos_k)))
        a = math.atan2(z, planar_r)
        b = math.atan2(self.l3 * math.sin(beta), self.l2 + self.l3 * math.cos(beta))
        return coxa, a - b, beta

    def foot_in_coxa(self, coxa: float, femur: float, tibia: float) -> np.ndarray:
        """Foot tip (mm) in the leg's coxa frame from relative joint angles (rad)."""
        alpha = femur + self.femur_rest
        beta = tibia + self.tibia_rest
        horiz = self.l1 + self.l2 * math.cos(alpha) + self.l3 * math.cos(alpha + beta)
        dz = self.l2 * math.sin(alpha) + self.l3 * math.sin(alpha + beta)
        return np.array([horiz * math.cos(coxa), horiz * math.sin(coxa), dz])

    def angles_in_coxa(
        self, x: float, y: float, z: float
    ) -> tuple[float, float, float]:
        """Relative joint angles (rad) for a coxa-frame foot target (mm), as leg_ik."""
        coxa, femur, tibia = self._solve_raw(x, y, z)
        return coxa, femur - self.femur_rest, tibia - self.tibia_rest

    # --- body frame ----------------------------------------------------------

    def foot_in_body(self, leg: int, angles) -> np.ndarray:
        """Foot tip (mm) in body frame B for one leg's (coxa, femur, tibia) angles."""
        c = self.foot_in_coxa(*angles)
        yaw = self.radial_yaw[leg]
        cy, sy = math.cos(yaw), math.sin(yaw)
        return np.array(
            [
                self.hip_xy[leg, 0] + cy * c[0] - sy * c[1],
                self.hip_xy[leg, 1] + sy * c[0] + cy * c[1],
                self.hip_z[leg] + c[2],
            ]
        )

    def angles_for_body(self, leg: int, foot_mm) -> tuple[float, float, float]:
        """Relative joint angles (rad) putting one leg's foot at a B point (mm)."""
        dx = foot_mm[0] - self.hip_xy[leg, 0]
        dy = foot_mm[1] - self.hip_xy[leg, 1]
        yaw = self.radial_yaw[leg]
        cy, sy = math.cos(yaw), math.sin(yaw)
        return self.angles_in_coxa(
            cy * dx + sy * dy, -sy * dx + cy * dy, foot_mm[2] - self.hip_z[leg]
        )

    def feet(self, q: np.ndarray) -> np.ndarray:
        """(6, 3) foot tips (mm, B) from (18,) or (6, 3) joint angles (rad)."""
        q = np.asarray(q, dtype=float).reshape(NUM_LEGS, 3)
        return np.array([self.foot_in_body(i, q[i]) for i in range(NUM_LEGS)])

    def home_feet(self) -> np.ndarray:
        """(6, 3) centred-servo foot tips (mm, B): every angle zero."""
        return self.feet(np.zeros(3 * NUM_LEGS))
