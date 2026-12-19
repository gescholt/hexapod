"""Training environment: the policy chooses where each foot lands; the step executor walks.

    env = FootholdEnv(worlds=("stones", "stones_hard"), seeds=range(16), speeds=(0.15,))
    obs, _ = env.reset(seed=0)
    obs, r, terminated, truncated, info = env.step(env.action_space.sample())

The policy replaces FootholdPlanner.choose and nothing else, at the planner's rate
(PLAN_HZ, 5 Hz) with the same link delay: every step it gets a height scan around each
leg's next touchdown and moves that touchdown by up to MAX_OFFSET in x and y. Ground height
and swing apex for the chosen spot are filled in from the height source, the executor's
reach check still applies (unreachable = default foothold), and rhythm, swing, contact
landing, IK and limits stay the executor's. This is the split proposed to the builder, so a
trained policy is something the Jetson could run, and it barely depends on the servo
model (still unidentified).

Heights: the true terrain (a grid of rays on the robot-free world, 5 mm), with the true
pose, for speed: no camera renders. Swapping in TerrainMap + leg odometry is the
sim-to-sim check before anything goes near the robot.

base: "nominal" (offsets from the executor's default touchdown) or "planner" (offsets
from FootholdPlanner's choice on the same heights: a residual on the hand-written
planner). Episodes end like analysis/terrain_walk.py: crossed, fell (tilt > 45 deg),
off_course (> 0.3 m sideways) or out of time.

Reward per decision (0.2 s): progress along the command (1 = walking at it), minus
sideways drift, tilt, servo stall time, offset size, missed landings and IK misses; +20
for crossing, -20 for falling or going round. Optional speed curriculum (see __init__).
"""
from __future__ import annotations

from functools import lru_cache

import gymnasium as gym
import mujoco
import numpy as np

from hexapod.footholds import Foothold, FootholdPlan
from hexapod.pose import tilt_from_quat
from hexapod.step_executor import StepExecutor
from hexapod.terrain import HeightQueries
from sim.footholds import LINK_LATENCY, PLAN_HZ, FootholdPlanner, PlannerConfig, frames
from sim.rollout import CTRL_HZ, rpy
from sim.scene import Scene, features, model
from sim.sensors import Sensors
from sim.servo import ServoIO
from sim.worlds import terrain_model

MAX_OFFSET = 0.05        # m: how far the policy may move a touchdown (the planner's search radius)
SCAN_N, SCAN_STEP = 7, 0.015    # height scan per leg: 7 x 7 points 1.5 cm apart around the touchdown
SCAN_CLIP = 0.06         # m: heights relative to the lift-off foot, clipped
PAST, OFF_COURSE, TIP_DEG = 0.3, 0.3, 45.0      # as analysis/terrain_walk.py
N_LEGS = 6
LEG_OBS = 3 + SCAN_N * SCAN_N   # retargetable, time to touchdown, swinging, scan
GLOBAL_OBS = 4                  # roll, pitch, commanded speed, body height error


class GridHeight(HeightQueries):
    """True ground height on a fixed grid (rays on the world without the robot), looked up
    nearest-cell: TerrainHeight's answers, precomputed so scans are array lookups."""

    def __init__(self, world: str, seed: int, x0: float, x1: float, half_y: float = 0.8, cell: float = 0.005):
        m, _ = terrain_model(world, seed)
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        self.cell, self.x0, self.y0 = cell, x0, -half_y
        xs, ys = np.arange(x0, x1, cell), np.arange(-half_y, half_y, cell)
        z = np.zeros((xs.size, ys.size))
        gid, down = np.zeros(1, np.int32), np.array([0.0, 0.0, -1.0])
        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                dist = mujoco.mj_ray(m, d, np.array([x, y, 2.0]), down, None, 1, -1, gid)
                z[i, j] = 2.0 - dist if dist >= 0 else 0.0
        self.z = z

    def many(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        i = np.clip(np.round((np.asarray(x) - self.x0) / self.cell).astype(int), 0, self.z.shape[0] - 1)
        j = np.clip(np.round((np.asarray(y) - self.y0) / self.cell).astype(int), 0, self.z.shape[1] - 1)
        return self.z[i, j]

    def __call__(self, x: float, y: float) -> float:
        return float(self.many(x, y))


def course_goal(scene: Scene) -> float:
    return max([f.pos[0] + max(f.size[:2]) for f in features(scene)] + [1.0]) + PAST


@lru_cache(maxsize=64)
def ground(world: str, seed: int) -> GridHeight:
    return GridHeight(world, seed, -0.6, course_goal(Scene(world=world, seed=seed)) + 0.6)


class FootholdEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, worlds=("stones", "stones_hard"), seeds=range(16), speeds=(0.15,), base: str = "nominal",
                 imu: bool = True, time_factor: float = 3.0, layouts=None, curriculum=None):
        """layouts: (world, seed) pairs to draw from instead of worlds x seeds. Each layout is a
        compiled model cached in the process (~120 MB), so a training worker should hold few.
        curriculum: speeds from easy to hard; the env starts at the first and moves up a
        level after crossing, down after failing in the first half of the course (the
        legged_gym terrain curriculum, on speed: new speeds cost no new models). None =
        draw from `speeds`."""
        self.curriculum, self.level = (tuple(curriculum) if curriculum else None), 0
        self.worlds, self.seeds, self.speeds = tuple(worlds), tuple(seeds), tuple(speeds)
        self.layouts = tuple(layouts) if layouts else tuple((w, s) for w in self.worlds for s in self.seeds)
        self.base, self.imu, self.time_factor = base, imu, time_factor
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (N_LEGS * LEG_OBS + GLOBAL_OBS,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (N_LEGS * 2,), np.float32)
        g = np.arange(SCAN_N) - (SCAN_N - 1) / 2
        self.scan = np.stack(np.meshgrid(g, g, indexing="ij"), -1).reshape(-1, 2) * SCAN_STEP
        self.ticks = int(round(CTRL_HZ / PLAN_HZ))           # control ticks per decision
        self.delay = int(round(LINK_LATENCY * CTRL_HZ))      # ticks until a plan arrives

    # ---------------------------------------------------------------- episode
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        o = options or {}
        r = self.np_random
        world, lay = self.layouts[r.integers(len(self.layouts))]
        world, lay = o.get("world", world), int(o.get("seed", lay))
        if self.curriculum:
            self.vx = float(o.get("vx", self.curriculum[self.level]))
        else:
            self.vx = float(o.get("vx", self.speeds[r.integers(len(self.speeds))]))
        self.scene = Scene(world=world, seed=lay)
        self.m = model(self.scene)
        self.d = mujoco.MjData(self.m)
        mujoco.mj_resetDataKeyframe(self.m, self.d, self.m.key("stand").id)
        self.io = ServoIO(self.m, self.d)
        self.H = ground(world, lay)
        self.goal = course_goal(self.scene)
        self.t_max = self.time_factor * self.goal / self.vx
        self.ex = StepExecutor(speed=self.vx)
        self.sens = Sensors(self.m, seed=int(r.integers(1 << 30)), imu=self.imu)
        self.planner = FootholdPlanner(self.H, PlannerConfig()) if self.base == "planner" else None
        self.cfg = PlannerConfig()
        self.plan, self.t, self.wide, self.steps, self.quat = None, 0.0, 0.0, 0, None
        self.counts = dict(self.ex.counts)
        return self._observe(), {}

    def _centres(self, states, to_world, to_odom):
        """Touchdown points (world xy) the action is relative to, per leg."""
        c = np.array([to_world(s.nominal)[:2] for s in states])
        if self.planner is not None:
            for k, s in enumerate(states):
                if not s.retargetable:
                    continue
                lo = to_world(s.liftoff)
                dt = max(0.0, s.t_touchdown - self.ex.t)
                ok = lambda p, i=s.leg, dt=dt: self.ex.reachable(i, to_odom(p), dt)
                xy, z, _ = self.planner.choose(c[k], self.H(*lo[:2]), ok)
                if np.isfinite(z):
                    c[k] = xy
        return c

    def _observe(self) -> np.ndarray:
        self.fr = frames(self.d, self.ex)
        to_world, to_odom = self.fr
        self.states = self.ex.plan_state()
        self.centre = self._centres(self.states, to_world, to_odom)
        yaw = rpy(self.d)[2]
        c, s = np.cos(yaw), np.sin(yaw)
        rot = self.scan @ np.array([[c, s], [-s, c]])     # scan grid turned to the heading
        out = []
        for k, st in enumerate(self.states):
            z_lo = to_world(st.liftoff)[2]
            pts = self.centre[k] + rot
            h = np.clip(self.H.many(pts[:, 0], pts[:, 1]) - z_lo, -SCAN_CLIP, SCAN_CLIP) / SCAN_CLIP
            dt = np.clip((st.t_touchdown - self.ex.t) / self.ex.band.period, 0, 1)
            out += [float(st.retargetable), dt, float(st.swinging), *h]
        if self.imu and self.quat is not None:
            roll, pitch = tilt_from_quat(self.quat)       # what the IMU says (biased)
        else:
            roll, pitch, _ = rpy(self.d)
        out += [roll * 5, pitch * 5, self.vx * 10, (self.ex.body_z - self.ex.h) * 20]
        return np.asarray(out, np.float32)

    def _make_plan(self, action) -> FootholdPlan:
        to_world, to_odom = self.fr
        a = np.clip(np.asarray(action, float).reshape(N_LEGS, 2), -1, 1) * MAX_OFFSET
        yaw = rpy(self.d)[2]
        c, s = np.cos(yaw), np.sin(yaw)
        plan = FootholdPlan(stamp=self.ex.t)
        for k, st in enumerate(self.states):
            if not st.retargetable or st.t_touchdown - self.ex.t > self.cfg.plan_ahead:
                continue
            xy = self.centre[k] + np.array([c * a[k, 0] - s * a[k, 1], s * a[k, 0] + c * a[k, 1]])
            z = self.H(*xy)
            p = to_odom(np.array([xy[0], xy[1], z]))
            if not self.ex.reachable(st.leg, p, max(0.0, st.t_touchdown - self.ex.t)):
                continue                                   # executor default, as for the planner
            lo = to_world(st.liftoff)
            apex = max(self.H.path_max(lo, xy, self.cfg.foot_margin), z, lo[2]) + self.cfg.clearance
            plan.footholds[st.leg] = Foothold(st.leg, st.next_swing, float(p[0]), float(p[1]), float(p[2]),
                                              float(to_odom(np.array([xy[0], xy[1], apex]))[2]))
        return plan

    def step(self, action):
        new_plan = self._make_plan(action)
        m, d, ex = self.m, self.d, self.ex
        sub = int(round(1 / (CTRL_HZ * m.opt.timestep)))
        x0, y0 = d.qpos[0], d.qpos[1]
        cmd, dt = np.array([self.vx, 0.0, 0.0]), 1.0 / CTRL_HZ
        sat, tilt, done = 0.0, 0.0, None
        limit = self.sens.P["servo"]["torque_limit"]
        for k in range(self.ticks):
            if k == self.delay:
                self.plan = new_plan
            obs = self.sens.update(d)
            self.quat = obs.quat
            self.io.command(ex.step(dt, cmd, obs.contact, self.plan, obs.q))
            for _ in range(sub):
                self.io.step()
            sat += float(np.mean(np.abs(d.actuator_force) >= 0.999 * limit))
            self.t += dt
            self.wide = max(self.wide, abs(d.qpos[1]))
            roll, pitch, _ = rpy(d)
            tilt = max(tilt, np.rad2deg(max(abs(roll), abs(pitch))))
            if tilt > TIP_DEG:
                done = "fell"
            elif self.wide > OFF_COURSE:
                done = "off_course"
            elif d.qpos[0] >= self.goal:
                done = "crossed"
            if done:
                break
        self.steps += 1
        T = self.ticks * dt
        progress = (d.qpos[0] - x0) / (self.vx * T)          # ~1 when walking at the command
        r = progress - 2.0 * abs(d.qpos[1] - y0) / (self.vx * T) - 0.05 * tilt - 2.0 * sat / self.ticks \
            - 0.02 * float(np.sum(np.square(action)))
        c = ex.counts                                          # executor trouble since the last step
        # IK misses are counted per control tick (at 0.15 m/s ~4 per decision even with good
        # footholds): penalise the share of ticks, so they cannot swamp the progress term
        r -= 0.2 * (c["misses"] - self.counts["misses"]) + 0.5 * (c["ik_misses"] - self.counts["ik_misses"]) / self.ticks
        self.counts = dict(c)
        if done == "crossed":
            r += 20.0
        elif done in ("fell", "off_course"):
            r -= 20.0
        truncated = done is None and self.t >= self.t_max
        info = {}
        if done or truncated:
            outcome = done or "stuck"
            info = {"outcome": outcome, "x": float(d.qpos[0]), "goal": self.goal, "t": self.t,
                    "world": self.scene.world, "seed": self.scene.seed, "vx": self.vx, "level": self.level}
            if self.curriculum:
                if outcome == "crossed":
                    self.level = min(self.level + 1, len(self.curriculum) - 1)
                elif d.qpos[0] < 0.5 * self.goal:
                    self.level = max(self.level - 1, 0)
        return self._observe(), float(r), bool(done), bool(truncated), info
