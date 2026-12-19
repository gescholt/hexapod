"""Open-loop periodic gait: foot targets in the body frame, turned into joint angles by IK.

Parameters follow the doc's notation: beta = fraction of the cycle a foot is on the ground,
T = cycle period, stride = foot travel relative to the body during stance. A command
(vx, vy, wz) sets the stride direction; with beta and T it fixes the speed:
    v = stride / (beta * T).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .kinematics import Geometry, body_ik, stance_feet

TRIPOD = (0.0, 0.5, 0.0, 0.5, 0.0, 0.5)      # alternating legs, needs beta >= 0.5
WAVE = tuple(i / 6 for i in (0, 3, 1, 4, 2, 5))   # one leg at a time, beta >= 5/6


def metachronal(g: Geometry, beta: float) -> tuple[float, ...]:
    """Phase offsets for walking along +x with duty factor beta.

    On each side a wave runs rear -> front with lag beta (as a cycle fraction); the two
    sides are half a cycle apart. beta = 1/2 gives the tripod, 2/3 a ripple, 5/6 the wave.
    Valid for 1/2 <= beta < 1 on a six-legged layout with three legs per side.
    """
    phi = np.deg2rad(np.array(g.mount_deg))
    left = np.sin(phi) > 0
    out = np.zeros(g.n_legs)
    for side in (True, False):
        idx = np.where(left == side)[0]
        order = idx[np.argsort(np.cos(phi[idx]))]       # rear -> front
        for k, i in enumerate(order):
            out[i] = (k * beta + (0.0 if side else 0.5)) % 1.0
    return tuple(out)


@dataclass
class GaitParams:
    period: float = 1.2          # s
    beta: float = 0.5            # duty factor
    step_height: float = 0.04    # m
    phase: tuple[float, ...] = TRIPOD


class Gait:
    def __init__(self, g: Geometry, foot_reach: float, body_height: float, p: GaitParams):
        """foot_reach: neutral foot distance from its coxa axis (params stance.foot_reach)."""
        self.g, self.p = g, p
        self.neutral = stance_feet(g, foot_reach, body_height)

    def feet(self, t: float, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0) -> np.ndarray:
        """Body-frame foot targets at time t for body velocity command (vx, vy, wz)."""
        return self.feet_phase(t / self.p.period, vx, vy, wz)

    def feet_phase(self, cycles: float, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0,
                   lift: float = 1.0) -> np.ndarray:
        """Foot targets at gait phase `cycles` (cycles elapsed, any real number).

        Driving the gait by phase rather than time lets a caller change the period on the
        fly without the legs jumping. `lift` scales the step height (0 = feet stay down).
        """
        p = self.p
        t_stance = p.beta * p.period
        out = self.neutral.copy()
        for i, f0 in enumerate(self.neutral):
            # Half-stride displacement of this foot over one stance phase (body moves +v,
            # so a planted foot moves -v in the body frame). Yaw handled to first order.
            vel = np.array([vx - wz * f0[1], vy + wz * f0[0]])
            half = 0.5 * vel * t_stance
            s = (cycles + p.phase[i]) % 1.0
            if s < p.beta:                       # stance: sweep +half -> -half
                u = s / p.beta
                out[i, :2] = f0[:2] + half * (1 - 2 * u)
            else:                                # swing: -half -> +half, lifted
                u = (s - p.beta) / (1 - p.beta)
                w = 0.5 - 0.5 * np.cos(np.pi * u)   # smooth start/stop
                out[i, :2] = f0[:2] + half * (2 * w - 1)
                out[i, 2] = f0[2] + lift * p.step_height * np.sin(np.pi * u)
        return out

    def joints(self, t: float, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0) -> np.ndarray:
        return body_ik(self.g, self.feet(t, vx, vy, wz))
