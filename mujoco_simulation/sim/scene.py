"""What is simulated: robot model + world + model variant, as one hashable value.

A Scene is plain data (frozen dataclass), so it can be a sweep key, a cache key, travel to a
worker process, or later to another machine or a batched GPU backend. `model(scene)` compiles
it once per process and caches it; callers make their own MjData per run.

Variants (servo stiffness, damping, friction, ...) are applied here and nowhere else: don't
mutate a compiled model in experiment code, add a field instead.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np

from sim.servo import NUMERIC
from sim.worlds import MODEL, Feature, build


@dataclass(frozen=True)
class Scene:
    world: str = "flat"
    seed: int = 0                       # layout of random world features
    kp: float | None = None             # servo stiffness, N*m/rad (None: params.yaml via the model)
    damping: float | None = None        # joint damping, N*m*s/rad (stands in for back-EMF)
    friction: float | None = None       # robot (feet) sliding friction; None: contacts use the world's 1.0
    extra_mass: float = 0.0             # kg added at the hub (payload, battery), inertia scaled with it
    # servo chain (sim/servo.py ServoIO): bus write rate, goal-to-action delay, gear play
    # (None: params.yaml servo bus_hz / delay / backlash_deg via the model; bus_hz=0: every 100 Hz target)
    bus_hz: float | None = None
    servo_delay: float | None = None    # s
    backlash_deg: float | None = None   # total play per joint
    profile_velocity: float | None = None  # rad/s, servo motion profile (0: off)
    profile_accel: float | None = None  # rad/s^2 (0: no acceleration limit)
    joint_friction: float | None = None  # N*m Coulomb friction per joint (gear train), MuJoCo frictionloss
    # contact and integration
    foot_timeconst: float | None = None  # s, contact stiffness of the robot's geoms (solref[0]; MuJoCo default 0.02)
    timestep: float | None = None       # s, physics step (model: 0.002)

    def with_(self, **kw) -> "Scene":
        return replace(self, **kw)


def _apply(m: mujoco.MjModel, s: Scene) -> None:
    if s.kp is not None:
        m.actuator_gainprm[:, 0] = s.kp
        m.actuator_biasprm[:, 1] = -s.kp
    if s.damping is not None:
        m.dof_damping[6:] = s.damping
    if s.friction is not None or s.foot_timeconst is not None:
        # a contact takes the larger friction of its two geoms (world geoms are 1.0) and mixes
        # their solref, unless one geom has the higher priority: give the robot's priority
        for i in range(m.ngeom):
            if m.geom_bodyid[i] != 0 and m.geom_contype[i]:      # robot collision geoms
                m.geom_priority[i] = 1
                if s.friction is not None:
                    m.geom_friction[i, 0] = s.friction
                if s.foot_timeconst is not None:
                    m.geom_solref[i, 0] = s.foot_timeconst
    if s.joint_friction is not None:
        m.dof_frictionloss[6:] = s.joint_friction
    if s.timestep is not None:
        m.opt.timestep = s.timestep
    if s.extra_mass:
        hub = m.body("hub").id
        k = 1.0 + s.extra_mass / m.body_mass[hub]
        m.body_mass[hub] *= k
        m.body_inertia[hub] *= k
        mujoco.mj_setConst(m, mujoco.MjData(m))         # subtree masses and other derived constants


# A compiled model is ~150 MB (mesh data) and compiles in ~75 ms: keep only a couple per
# process. With 64 per worker a sweep over many scenes ran 24 workers out of memory, the
# kernel killed workers and Pool.map waited forever.
@lru_cache(maxsize=2)
def _compiled(s: Scene) -> tuple[mujoco.MjModel, tuple[Feature, ...]]:
    edit = None
    over = (s.bus_hz, s.servo_delay, None if s.backlash_deg is None else np.deg2rad(s.backlash_deg),
            s.profile_velocity, s.profile_accel)
    if any(v is not None for v in over):
        def edit(spec):                                 # read back by sim/servo.py
            n = spec.numeric(NUMERIC)
            io = list(n.data) + [0.0] * (5 - len(n.data))
            for k, v in enumerate(over):
                if v is not None:
                    io[k] = float(v)
            n.size, n.data = len(io), io
    m, feats = build(s.world, s.seed, MODEL, edit=edit)
    _apply(m, s)
    return m, tuple(feats)


def model(s: Scene = Scene()) -> mujoco.MjModel:
    """Compiled model for a scene, cached per process. Treat it as read-only."""
    return _compiled(s)[0]


def features(s: Scene) -> tuple[Feature, ...]:
    """Ground truth of the world's terrain features."""
    return _compiled(s)[1]


def model_file() -> Path:
    return MODEL
