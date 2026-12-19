"""Planner side of the foothold split, in the sim: ground truth heights, a foothold planner,
and the policy that runs planner and executor at their own rates.

    pol = foothold_policy(Scene(world="stones", seed=1), cmd=(0.05, 0, 0))
    rollout(model(scene), pol, t_end, settle=0.0)

FootholdPlanner stands in for the Jetson. Its heights come either from the truth
(TerrainHeight, rays on a robot-free copy of the world: isolates what foothold choice buys)
or from the head depth camera (CameraMapper -> hexapod.terrain.TerrainMap, a height map
with memory). Both use the robot's true pose (perfect localisation); an estimated pose
replaces it later. It plans at PLAN_HZ and its plans reach the executor LINK_LATENCY later.
The executor only sees sensor Obs contact states (sim/sensors.py) and the plans.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
import yaml

from hexapod.follow import LineHold
from hexapod.footholds import Foothold, FootholdPlan, LegPlanState
from hexapod.kinematics import leg_fk, leg_to_body
from hexapod.pose import LegOdometry, Pose, PoseEKF, PoseHistory, tilt_from_quat
from hexapod.self_mask import SelfMask
from hexapod.step_executor import StepExecutor
from hexapod.terrain import HeightQueries, TerrainMap, depth_to_points
from sim.scene import Scene
from sim.sensors import Sensors
from sim.worlds import terrain_model

ROOT = Path(__file__).resolve().parent.parent

PLAN_HZ = 5.0
LINK_LATENCY = 0.05      # s, Jetson -> board
ODOM_POSE_SIGMA = (0.5, 0.003)   # deg, m: frame-to-frame pose uncertainty of leg odometry (+ IMU tilt)


class TerrainHeight(HeightQueries):
    """Ground height (world z of the top surface) at any (x, y), from rays on the world alone."""
    CELL = 0.0025

    def __init__(self, world: str, seed: int = 0):
        self.m, _ = terrain_model(world, seed)
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        self.cache: dict[tuple[int, int], float] = {}
        self.gid = np.zeros(1, np.int32)

    def __call__(self, x: float, y: float) -> float:
        k = (int(round(x / self.CELL)), int(round(y / self.CELL)))
        h = self.cache.get(k)
        if h is None:
            p = np.array([k[0] * self.CELL, k[1] * self.CELL, 2.0])
            dist = mujoco.mj_ray(self.m, self.d, p, np.array([0.0, 0.0, -1.0]), None, 1, -1, self.gid)
            h = 2.0 - dist if dist >= 0 else 0.0
            self.cache[k] = h
        return h


@dataclass
class PlannerConfig:
    search_radius: float = 0.05     # m around the default touchdown
    grid: float = 0.01              # m candidate spacing
    foot_margin: float = 0.025      # m: a foothold this close to an edge counts as on it
    max_edge: float = 0.004         # m height change within foot_margin that is still "flat"
    clearance: float = 0.02         # m above the highest ground along the swing path
    height_cost: float = 1.0        # m of distance one m of height change from the lift-off is worth
    plan_ahead: float = 1.0         # s: plan touchdowns due within this
    sigma_cost: float = 3.0         # m of distance one m of height uncertainty (map sigma) is worth
    sigma_clear: float = 2.0        # extra swing clearance, in height sigmas at the foothold


class FootholdPlanner:
    """Picks footholds from any height source with HeightQueries (TerrainHeight = truth,
    TerrainMap = what the camera has seen). Unknown ground is never chosen; a leg with
    no known flat spot gets no foothold (the executor lands it at its default spot).
    Map uncertainty (sigma: far, old or disputed cells) costs like distance and adds swing
    clearance; exact sources have sigma 0, so plans on the truth are unchanged."""

    def __init__(self, terrain: HeightQueries, cfg: PlannerConfig | None = None):
        self.terrain, self.cfg = terrain, cfg or PlannerConfig()
        c = self.cfg
        r = np.arange(-c.search_radius, c.search_radius + 1e-9, c.grid)
        X, Y = np.meshgrid(r, r)
        keep = np.hypot(X, Y) <= c.search_radius + 1e-9
        offs = np.stack([X[keep], Y[keep]], 1)
        self.offsets = offs[np.argsort(np.hypot(offs[:, 0], offs[:, 1]))]   # nearest first

    def choose(self, xy: np.ndarray, z_ref: float, ok=lambda p: True) -> tuple[np.ndarray, float, bool]:
        """Best spot near xy (world): flat (no edge within foot_margin), reachable (`ok`
        on the xyz), then least distance + height_cost * |height change from z_ref|.
        Falls back to the flattest reachable known spot. Returns (xy, ground z, found
        flat); z is NaN when nothing near xy is known."""
        c, T = self.cfg, self.terrain
        best, best_cost, flattest, best_edge = None, np.inf, None, np.inf
        for o in self.offsets:
            p = xy + o
            z = T(*p)
            if np.isnan(z) or not ok(np.array([p[0], p[1], z])):
                continue
            e = T.edge(p[0], p[1], c.foot_margin)
            if e <= c.max_edge:
                cost = np.hypot(*o) + c.height_cost * abs(z - z_ref) + c.sigma_cost * T.sigma(*p)
                if cost < best_cost:
                    best, best_cost = p, cost
            elif np.isfinite(e) and e < best_edge:
                flattest, best_edge = p, e
        if best is not None:
            return best, T(*best), True
        if flattest is not None:
            return flattest, T(*flattest), False
        return xy, float("nan"), False

    def plan(self, now: float, legs: list[LegPlanState], to_world, to_odom, reachable=None) -> FootholdPlan:
        """to_world / to_odom: map points between the executor's odom frame and the world.
        reachable(leg, p_odom, dt_ahead): the executor's reach check (robot geometry)."""
        out = FootholdPlan(stamp=now)
        for s in legs:
            if not s.retargetable or s.t_touchdown - now > self.cfg.plan_ahead:
                continue
            lo = to_world(s.liftoff)
            dt = max(0.0, s.t_touchdown - now)
            ok = (lambda p, leg=s.leg, dt=dt: reachable(leg, to_odom(p), dt)) if reachable else (lambda p: True)
            z_lo = self.terrain(*lo[:2])
            if np.isnan(z_lo):
                z_lo = lo[2]                      # the foot itself says where the ground was
            xy, z, _ = self.choose(to_world(s.nominal)[:2], z_lo, ok)
            if np.isnan(z):
                continue                          # nothing known there: default foothold
            ground = self.terrain.path_max(lo, xy, self.cfg.foot_margin)
            apex = np.nanmax([ground, z, z_lo]) + self.cfg.clearance + self.cfg.sigma_clear * self.terrain.sigma(*xy)
            o = to_odom(np.array([xy[0], xy[1], z]))
            top = to_odom(np.array([xy[0], xy[1], apex]))
            out.footholds[s.leg] = Foothold(s.leg, s.next_swing, float(o[0]), float(o[1]), float(o[2]),
                                            float(top[2]))
        return out


TruthPlanner = FootholdPlanner     # with TerrainHeight: the old name


class CameraMapper:
    """The head depth camera feeding a TerrainMap at `hz`. Each frame arrives `latency` s
    after it was taken and is inserted with the camera pose and the joint angles the robot
    had when it was taken (`stamped`; False = the pose at arrival, a robot that ignores
    the frame's timestamp). The robot's legs are cut out of the depth image by
    `self_mask`: "fk" from the joint angles (hexapod.self_mask, what the robot can do),
    "sim" MuJoCo's segmentation (exact), "none". With the true pose (pose=None in update)
    the map is in the world frame."""

    def __init__(self, m: mujoco.MjModel, hz: float = 5.0, max_range: float = 1.5, cell: float = 0.01,
                 noise: bool = True, seed: int = 0, quantile: float | None = 0.5,
                 pitch_error_deg: float = 0.0, scale: float = 0.5, pose_sigma: tuple = (0.0, 0.0),
                 roll_error_deg: float = 0.0, mount_offset=(0.0, 0.0, 0.0), calibrate: bool = False,
                 noise_params: dict | None = None, self_mask: str = "fk", mask_margin: float = 0.01,
                 latency: float | None = None, stamped: bool = True):
        """scale: render resolution as a fraction of the camera's (half is ~3 mm per pixel at
        0.5 m, still finer than the 1 cm cells). pitch_error_deg: the camera is pitched this much further down than the robot
        believes (mount/calibration error): the map is built with the believed pose.
        pose_sigma: (tilt deg, height m) uncertainty of the pose the map is built with,
        per frame: (0, 0) with the true pose; the leg-odometry pose jumps a few mm and
        a fraction of a degree between frames. noise_params: params.yaml-shaped dict for
        DepthNoise (worse-camera experiments) and the latency; None reads params.yaml.
        mask_margin: m added to the leg hull in the "fk" mask. latency: s from exposure to
        the frame reaching the mapper; None = params.yaml sensors.depth.latency."""
        from sim.camera_feed import Camera
        from sim.sensors import DepthNoise
        self.cam, self.hz, self.max_range = Camera(m, scale=scale), hz, max_range
        self.noise = DepthNoise(noise_params, seed=seed, scale=scale) if noise else None
        k = self.noise.k if self.noise is not None else 1e-4
        self.map = TerrainMap(cell=cell, quantile=quantile, sigma_k=k, sigma_tilt_deg=pose_sigma[0],
                              sigma_z=pose_sigma[1])
        self.next_t, self.frames, self.last = 0.0, 0, None
        cid = self.cam.cid
        assert m.body(m.cam_bodyid[cid]).name == "hub"
        self.mount_pos = m.cam_pos[cid].copy()                     # camera in the body frame
        self.mount_mat = np.zeros(9)
        mujoco.mju_quat2Mat(self.mount_mat, m.cam_quat[cid])
        self.mount_mat = self.mount_mat.reshape(3, 3)
        a = np.deg2rad(pitch_error_deg)          # about the camera x axis (image right)
        b = np.deg2rad(roll_error_deg)           # about the optical axis
        self.mount_err = (np.array([[1, 0, 0], [0, np.cos(a), np.sin(a)], [0, -np.sin(a), np.cos(a)]])
                          @ np.array([[np.cos(b), -np.sin(b), 0], [np.sin(b), np.cos(b), 0], [0, 0, 1]]))
        self.mount_offset = np.asarray(mount_offset, float)   # believed - true mount position, body frame
        self.fix = None                          # hexapod.calib.MountFix once calibrated
        self.calibrate_first = calibrate         # calibrate from the first frame (standing, all feet down)
        assert self_mask in ("fk", "sim", "none"), self_mask
        self.self_mask = self_mask
        self.legs = SelfMask(margin=mask_margin) if self_mask == "fk" else None
        if latency is None:
            p = noise_params or yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
            latency = float(p["sensors"]["depth"].get("latency", 0.0))
        self.latency, self.stamped = latency, stamped
        self.hist = PoseHistory(keep=max(0.5, 3 * latency))
        self.pending: list[tuple[float, np.ndarray, np.ndarray | None]] = []

    def mount(self) -> tuple[np.ndarray, np.ndarray]:
        """The camera in the body frame as the robot believes it (injected errors, then the
        calibration fix)."""
        C = np.eye(3) if self.fix is None else self.fix.C
        off = self.mount_offset + (0.0 if self.fix is None else self.fix.dpos)
        return self.mount_pos + off, self.mount_mat @ self.mount_err @ C

    def _keep(self, depth: np.ndarray, seg: np.ndarray | None, q: np.ndarray) -> np.ndarray | None:
        """Pixels to map (False on the robot's legs)."""
        if self.self_mask == "sim":
            return seg
        if self.self_mask == "none":
            return None
        h, w = depth.shape
        return ~self.legs.image(q, *self.mount(), self.cam.fovy, w, h)

    def _capture(self, d):
        _, depth, seg = self.cam.capture(d, rgb=False, robot_mask=self.self_mask == "sim")
        if self.noise is not None:
            depth = self.noise(depth)
        return depth, seg

    def calibrate(self, d: mujoco.MjData, feet_body: np.ndarray, max_range: float = 0.6,
                  q: np.ndarray | None = None):
        """Mount calibration from the floor in view and the feet (hexapod.calib): standing
        on flat floor, all feet down; feet_body and q (None: the true joint angles) are the
        measured joint angles. Corrects every later frame."""
        from hexapod.calib import calibrate_mount
        depth, seg = self._capture(d)
        mask = self._keep(depth, seg, d.qpos[7:].copy() if q is None else q)
        pc = depth_to_points(depth, self.cam.fovy, np.zeros(3), np.eye(3), mask, max_range)
        M = self.mount_mat @ self.mount_err                    # what the robot believes
        self.fix = calibrate_mount(pc, feet_body, self.mount_pos + self.mount_offset, M)
        return self.fix

    def camera_pose(self, d: mujoco.MjData, pose: Pose | None) -> tuple[np.ndarray, np.ndarray]:
        """The camera pose (position, rotation) the robot would use now: through its pose
        estimate, or (pose None) the true hub pose with the believed mount."""
        if pose is None:
            hub = self.cam.m.cam_bodyid[self.cam.cid]
            R, p = d.xmat[hub].reshape(3, 3), d.xpos[hub]
        else:
            R, p = pose.R, pose.t
        mpos, mmat = self.mount()
        return p + R @ mpos, R @ mmat

    def update(self, t: float, d: mujoco.MjData, pose: Pose | None = None, q: np.ndarray | None = None) -> bool:
        """Call every control tick. pose: the robot's own body pose estimate (body -> map
        frame); None = the true pose (map in the world frame). q: the joint angles the robot
        read (None: the true ones). Takes a frame when due; inserts the frames that have
        arrived. Returns True when a frame went into the map."""
        q = d.qpos[7:].copy() if q is None else np.asarray(q, float)
        pos, mat = self.camera_pose(d, pose)
        self.hist.add(t, mat, pos, q)
        if t >= self.next_t - 1e-9:
            self.next_t += 1.0 / self.hz
            self.pending.append((t, *self._capture(d)))
        done = False
        while self.pending and self.pending[0][0] + self.latency <= t + 1e-9:
            tc, depth, seg = self.pending.pop(0)
            ts = tc if self.stamped else t
            mat, pos, qs = self.hist.at(ts)
            mask = self._keep(depth, seg, qs)
            self.map.insert(depth_to_points(depth, self.cam.fovy, pos, mat, mask, self.max_range), ts, pos)
            self.last = {"depth": depth, "mask": np.ones(depth.shape, bool) if mask is None else mask,
                         "pos": pos, "mat": mat, "t": ts}
            self.frames += 1
            done = True
        return done


def frames(d: mujoco.MjData, ex: StepExecutor):
    """Perfect localisation: maps between the executor's odom frame and the world. The odom
    frame is taken as level, placed at the true hub position and heading: true x, y, yaw and
    height, but not the body's roll and pitch. Mapping through the true tilt instead closes
    a loop (body pitches up -> ground ahead looks lower in the body frame -> front feet sent
    lower -> body pitches further); with the level map, feet go to their true relative
    heights and that levels the body. On the robot the Jetson does this with its own pose
    estimate."""
    w, x, y, z = d.qpos[3:7]
    return level_frames(d.qpos[:3], np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)), ex)


def level_frames(hub: np.ndarray, yaw: float, ex: StepExecutor):
    """Maps between the executor's odom frame and a planner frame in which the hub is at
    `hub` with heading `yaw` (level: no roll or pitch; see frames())."""
    a = yaw - ex.odom[2]
    c, s_ = np.cos(a), np.sin(a)
    Rz = np.array([[c, -s_, 0.0], [s_, c, 0.0], [0.0, 0.0, 1.0]])
    hub = np.asarray(hub, float).copy()
    base = np.array([ex.odom[0], ex.odom[1], ex.body_z])

    def to_world(p):
        return hub + Rz @ (np.asarray(p, float) - base)

    def to_odom(p):
        return base + Rz.T @ (np.asarray(p, float) - hub)
    return to_world, to_odom


def foothold_policy(scene: Scene, cmd=(0.05, 0.0, 0.0), plan: bool | str = True, sensors: Sensors | None = None,
                    cfg=None,
                    executor: StepExecutor | None = None, seed: int = 0, log: list | None = None,
                    mapper_kw: dict | None = None, speed: float | None = None,
                    plan_hz: float = PLAN_HZ, latency: float = LINK_LATENCY, probes: bool = False,
                    hold: bool | None = None):
    """Rollout policy: Sensors -> StepExecutor, with foothold plans when `plan`: "truth"
    (or True) plans on the true terrain, "camera" on the head camera's TerrainMap (both
    with the true pose), "odom" on the camera map built and used with the robot's own
    pose estimate (hexapod.pose.LegOdometry: servo positions and the executor's contact
    state only), "odom_imu" the same with roll and pitch from an IMU (biased), "ekf" with
    hexapod.pose.PoseEKF instead (gyro heading, gravity tilt, feet, slip gate).
    Camera modes: mapper_kw calibrate=True calibrates the camera mount from the first frame
    (standing on flat floor, hexapod.calib); probes=True fuses each landed foot into the map
    as a height reading and records map - foot height where the map knew the spot
    (policy.state["probe_resid"]: a running check on calibration and pose height).
    hold: heading / line hold (hexapod.follow.LineHold, policy.hold) on the controller's pose;
    default on where that pose sees turning: truth and camera (true pose) and ekf (gyro);
    off for contact (no pose) and odom / odom_imu (heading from the feet only)."""
    from sim.scene import model
    m = model(scene)
    sens = sensors or Sensors(m, seed=seed)
    ex = executor or (StepExecutor(cmd=cmd, cfg=cfg) if speed is None else StepExecutor(speed=speed, cfg=cfg))
    kw = dict(mapper_kw or {})
    if plan in ("odom", "odom_imu", "ekf"):
        kw.setdefault("pose_sigma", ODOM_POSE_SIGMA)
    mapper = CameraMapper(m, seed=seed, **kw) if plan in ("camera", "odom", "odom_imu", "ekf") else None
    legodo = LegOdometry(ex.g) if plan in ("odom", "odom_imu") else PoseEKF(ex.g) if plan == "ekf" else None
    if plan in ("odom_imu", "ekf") and sensors is None:
        sens = Sensors(m, seed=seed, imu=True)
    planner = None
    if mapper is not None:
        planner = FootholdPlanner(mapper.map)
    elif plan:
        planner = FootholdPlanner(TerrainHeight(scene.world, scene.seed))
    state = {"next_plan": 0.0, "queue": [], "plan": None, "q_t": -1.0, "pose": None, "frames": None,
             "cmd": np.asarray(cmd, float), "gyro": [], "t_upd": None, "down": set(), "probe_resid": [],
             "calib": None}
    probe_sigma = float(np.hypot(0.003, kw.get("pose_sigma", (0.0, 0.0))[1]))

    def feet_body(q):
        q = np.reshape(q, (6, 3))
        return np.array([leg_to_body(ex.g, i, leg_fk(ex.g, q[i])) for i in range(6)])
    ekf = isinstance(legodo, PoseEKF)
    dt = 0.01
    # heading / line hold needs a pose that sees the robot turn: the EKF (gyro), or the true
    # pose where the controller already assumes perfect localisation. Leg odometry (odom,
    # odom_imu: IMU roll/pitch only) takes its heading from feet it assumes hold, so it cannot
    # see a slip-turn, and holding its heading drove odom 1.1 m off course on stones_hard.
    default_hold = plan in ("truth", True, "camera", "ekf")
    hold = LineHold() if (default_hold if hold is None else hold) else None

    def held_pose(d):
        if hold is None:
            return None
        if legodo is not None:
            p = state["pose"]
            return None if p is None else (p.t[0], p.t[1], p.rpy[2])
        w, x, y, z = d.qpos[3:7]
        return (d.qpos[0], d.qpos[1], np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))

    def policy(t, d):
        obs = sens.update(d)
        if ekf and legodo.use_acc and obs.acc is not None:
            legodo.imu(obs.gyro, obs.acc, dt)               # 100 Hz inertial prediction
        elif obs.gyro is not None:
            state["gyro"].append(obs.gyro)
        if legodo is not None and obs.q_t != state["q_t"]:       # a new servo position read
            state["q_t"] = obs.q_t
            tilt = tilt_from_quat(obs.quat) if obs.quat is not None else None
            if ekf:
                dt_u = 0.0 if state["t_upd"] is None else t - state["t_upd"]
                gyro = np.mean(state["gyro"], axis=0) if state["gyro"] else None
                state["pose"] = legodo.update(obs.q, ex.down(), ex.odom, ex.body_z, tilt, gyro, dt_u)
                state["gyro"], state["t_upd"] = [], t
            else:
                state["pose"] = legodo.update(obs.q, ex.down(), ex.odom, ex.body_z, tilt)
        pose = state["pose"]
        if pose is not None and obs.quat is not None:
            pose = pose.with_tilt(tilt_from_quat(obs.quat))   # IMU read with the frame, not 20 ms old
        if mapper is not None and mapper.calibrate_first and state["calib"] is None:
            try:
                state["calib"] = mapper.calibrate(d, feet_body(obs.q), q=obs.q)
            except ValueError as e:                       # no floor in view: stay uncalibrated
                state["calib"] = str(e)
        if mapper is not None and probes and (legodo is None or pose is not None):
            down = ex.down()
            new = down - state["down"]
            state["down"] = down
            if new:
                fb = feet_body(obs.q)
                if pose is None:                          # perfect localisation, as the camera mode
                    hub = m.body("hub").id
                    R, p0 = d.xmat[hub].reshape(3, 3), d.xpos[hub]
                    to_map = lambda f: p0 + R @ f       # noqa: E731
                else:
                    to_map = pose.to_odom
                for i in sorted(new):
                    f = to_map(fb[i])
                    zm = mapper.map(f[0], f[1])
                    if np.isfinite(zm):
                        state["probe_resid"].append((t, i, float(zm - f[2])))
                    mapper.map.insert_probe(f[0], f[1], f[2], probe_sigma, t)
        if mapper is not None and (legodo is None or pose is not None):
            mapper.update(t, d, pose, obs.q)
        if planner is not None and t >= state["next_plan"] - 1e-9 and (legodo is None or pose is not None):
            fr = frames(d, ex) if legodo is None else level_frames(pose.t, pose.rpy[2], ex)
            state["frames"] = fr
            p = planner.plan(ex.t, ex.plan_state(), *fr, reachable=ex.reachable)
            state["queue"].append((t + latency, p))
            state["next_plan"] += 1.0 / plan_hz
        while state["queue"] and state["queue"][0][0] <= t + 1e-9:
            state["plan"] = state["queue"].pop(0)[1]
        cmd_out = state["cmd"] if hold is None else hold(state["cmd"], held_pose(d))
        q = ex.step(dt, cmd_out, obs.contact, state["plan"], obs.q)
        if log is not None:
            log.append({"t": t, "contact": obs.contact.copy(), "feet": [leg.cmd.copy() for leg in ex.legs],
                        "odom": ex.odom.copy(), "body_z": ex.body_z})
        return q
    policy.executor, policy.sensors, policy.planner, policy.mapper = ex, sens, planner, mapper
    policy.odometry, policy.state, policy.hold = legodo, state, hold

    def set_command(target):
        state["cmd"] = np.asarray(target, float)
    policy.set_command = set_command
    return policy


PLAN_MODES = {"contact": False, "planned": "truth", "camera": "camera", "odom": "odom", "odom_imu": "odom_imu",
              "ekf": "ekf"}


class FootholdDriver:
    """The foothold controllers (step executor + planner) behind the interface sim/teleop.py
    drives hexapod.teleop.TeleopController through: step(dt, target), status(), lim, cmd,
    reset(). The rhythm is the gait-table band for `speed`; commands are capped at that
    band's speed. The executor keeps stepping when the command is zero (no idle stand),
    and body height is its own (set_height does nothing)."""

    def __init__(self, scene: Scene, mode: str, d: mujoco.MjData, speed: float = 0.1):
        from types import SimpleNamespace
        self.scene, self.mode, self.d, self.speed = scene, mode, d, speed
        self.reset()
        t = self.ex.control.teleop
        self.lim = SimpleNamespace(v_max=min(self.ex.band.v, t["v_max"]), wz_max=t["wz_max"])
        from hexapod.kinematics import stance_radius
        self.foot_radius = stance_radius(self.ex.g, self.ex.P["stance"]["foot_reach"])
        self.g, self.params = self.ex.g, self.ex.P

    def reset(self) -> None:
        self.policy = foothold_policy(self.scene, (0.0, 0.0, 0.0), plan=PLAN_MODES[self.mode],
                                      seed=self.scene.seed, speed=self.speed)
        self.ex = self.policy.executor
        self.q = self.ex.q

    @property
    def cmd(self) -> np.ndarray:
        return self.ex.cmd

    @property
    def band(self):
        return self.ex.band

    lift = 1.0
    blending = False

    @property
    def height_target(self) -> float:
        return self.ex.h

    def set_height(self, h: float) -> None:
        pass

    @property
    def ik_misses(self) -> int:
        return self.ex.counts["ik_misses"]

    def step(self, dt: float, target) -> np.ndarray:
        tgt = np.array(target, float)
        v = np.hypot(tgt[0], tgt[1])
        if v > self.lim.v_max:
            tgt[:2] *= self.lim.v_max / v
        tgt[2] = np.clip(tgt[2], -self.lim.wz_max, self.lim.wz_max)
        self.policy.set_command(tgt)
        self.q = self.policy(self.d.time, self.d)
        return self.q

    def status(self) -> dict:
        ex, c = self.ex, self.ex.cmd
        return {"vx": c[0], "vy": c[1], "wz": c[2], "beta": ex.band.beta, "period": ex.band.period,
                "height": ex.body_z, "lift": 1.0, "blending": False, "ik_misses": self.ik_misses}

    # ---------------------------------------------------------------- for the viewer
    def overlay(self) -> dict:
        """What to draw: swing targets (planner frame ~ world), the map frame's known
        cells near the robot, the pose estimate. All in the planner's frame, which is the
        world in truth/camera modes and the robot's own estimate frame in odom modes
        (starts equal to the world at reset)."""
        st, ex = self.policy.state, self.ex
        fr = st["frames"]
        targets = []
        if fr is not None:
            to_world = fr[0]
            for i, leg in enumerate(ex.legs):
                if leg.swinging and not leg.landed:
                    targets.append((to_world(leg.p1), leg.src is not None, i))
        steps = []                                  # (leg, xyz) the latest plan wants, planner frame
        plan = st["plan"]
        if fr is not None and plan is not None:
            for leg_i, f in plan.footholds.items():
                steps.append((leg_i, fr[0](np.array([f.x, f.y, f.z]))))
        mp = self.policy.mapper
        cfg = self.policy.planner.cfg if self.policy.planner is not None else PlannerConfig()
        return {"targets": targets, "steps": steps, "planner_cfg": cfg, "mapper": mp,
                "map": mp.map if mp is not None else None,
                "pose": st["pose"], "map_frames": mp.frames if mp is not None else 0}
