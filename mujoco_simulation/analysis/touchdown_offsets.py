"""Vision-placed feet with the firmware gait: what per-leg touchdown offsets buy.

    uv run python analysis/touchdown_offsets.py                  # ~2 min on 24 cores
    uv run python analysis/touchdown_offsets.py --worlds stones stones_hard --seeds 2

The design question (beads hexapod_src-omq.9): the OpenRB-150 has ~2 KB of RAM left, so
the full step executor (hexapod/step_executor.py) will not fit there. The small change
would be: the firmware keeps its Mark III tripod, and the Jetson sends, per leg, an
offset for its next touchdown (dx, dy in the body frame, capped at +-MAX_OFFSET; ground
dz; optionally a swing apex). Each offset blends in during the swing travel and holds
for the stance after it. This runs that design in the loop with the planner the
executor uses (sim/footholds.py FootholdPlanner) and compares it with what the robot has
today and with the full executor.

Controllers (all straight along +x, like analysis/terrain_walk.py):

  fw         firmware tripod, no offsets: the robot today
  fw_xy      + dx, dy from the planner on the true terrain (feet off edges; body height fixed)
  fw_xyz     + ground dz per foot, body height follows the planted feet
  fw_apex    + swing apex per foot (lift enough to clear what the swing passes over)
  cam_apex   fw_apex with the planner on the head camera's TerrainMap instead of the truth
  executor   the full step executor + camera planner (terrain_walk "camera"): the upper bound
  cam_odom_imu  cam_apex through the robot's own pose: leg odometry + IMU tilt (no line hold)
  cam_ekf       cam_apex through PoseEKF (feet, gyro heading, gravity tilt)
  executor_ekf  the executor with PoseEKF (terrain_walk "ekf")
  cam_*_contact / cam_*_loaded  planted feet = lagged stance phase AND the foot's contact state
                TOUCH/LOADED (or LOADED only), instead of the phase alone

    uv run python analysis/touchdown_offsets.py --controllers cam_apex cam_odom_imu cam_ekf executor \
        executor_ekf --out results/touchdown_offsets_pose.csv          # own-pose check, ~90 s

The offset controllers use the true pose and hold the line with it (hexapod.follow.LineHold,
as the executor's camera mode does): on the robot both come from the Jetson. Plans run at
PLAN_HZ and reach the gait LINK_LATENCY later; a leg takes no new plan after SWING_LOCK of
its swing. A leg with no plan (nothing known there) lands at its nominal spot, dz = 0.
"""
from __future__ import annotations

import argparse
import sys
from collections import defaultdict
from itertools import product
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from analysis.terrain_walk import OFF_COURSE, PAST, TIP_DEG
from analysis.terrain_walk import make_policy as terrain_policy
from hexapod.contact import Contact
from hexapod.follow import LineHold
from hexapod.kinematics import Geometry, body_to_leg, leg_ik, stance_feet
from hexapod.pose import LegOdometry, PoseEKF, tilt_from_quat
from sim.firmware_gait import DIVISOR, ORIGIN, STEPS, leg_state, yaw_travel
from sim.footholds import (
    LINK_LATENCY,
    ODOM_POSE_SIGMA,
    PLAN_HZ,
    CameraMapper,
    FootholdPlanner,
    TerrainHeight,
)
from sim.rollout import CTRL_HZ, Tilt, rollout, tilt_deg
from sim.runner import run_many, write_rows
from sim.scene import Scene, features, model
from sim.sensors import Sensors

P = yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
G = Geometry.load()
HOME = stance_feet(G, P["stance"]["foot_reach"], P["stance"]["body_height"])

WORLDS = ("flat", "slats", "rough", "rubble", "stones", "stones_hard", "stairs")
CONTROLLERS = ("fw", "fw_xy", "fw_xyz", "fw_apex", "cam_apex", "cam_odom_imu", "cam_ekf",
               "cam_odom_imu_contact", "cam_ekf_contact", "cam_odom_imu_loaded", "cam_ekf_loaded",
               "executor", "executor_ekf")
MODE = {"fw": None, "fw_xy": "xy", "fw_xyz": "xyz", "fw_apex": "apex", "cam_apex": "apex"}
MODE.update({c: "apex" for c in CONTROLLERS if c.startswith(("cam_odom", "cam_ekf"))})
POSE = {c: ("ekf" if "ekf" in c else "odom_imu") for c in MODE if c.startswith(("cam_odom", "cam_ekf"))}
PLANTED = {c: c.rsplit("_", 1)[1] for c in POSE if c.endswith(("_contact", "_loaded"))}   # else "phase"
TAU = 0.120            # s per step: the slowest firmware setting (speed knob at 0)
STRIDE = 0.060         # m, firmware default
STEP_H = 0.030         # m, firmware default
MAX_OFFSET = 0.050     # m, per axis: what the message allows
SWING_LOCK = 0.6       # fraction of the swing after which a leg keeps its target
HEIGHT_RATE = 0.05     # m/s, body height follows the planted feet at most this fast
PLANT_LAG = 0.04       # s, commanded gait phase -> where the servos are (sim: bus + profile; fit on the robot)
PLANT_MARGIN = 0.0     # step periods trimmed off each end of the stance (a tripod has only 3 feet down: trimming starves the fit)
YAW = lambda d: np.arctan2(2 * (d.qpos[3] * d.qpos[6] + d.qpos[4] * d.qpos[5]),
                           1 - 2 * (d.qpos[5] ** 2 + d.qpos[6] ** 2))


def rho(leg: int, t: float) -> float:
    """Relative keyframe position of `leg`: stance on [2, 6], swing 6 -> 8 = 0 -> 2."""
    return (t / TAU + 1 - ORIGIN[leg]) % STEPS


def swing_frac(r: float) -> float | None:
    """0 at lift-off .. 1 at touchdown; None in stance."""
    return None if 2.0 <= r <= 6.0 else ((r - 6.0) % STEPS) / DIVISOR


def smooth(u: float) -> float:
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


class Touchdown:
    """One leg's placement: body-frame xy offset, ground z (world) and swing apex (world)."""
    __slots__ = ("apex", "off", "z")

    def __init__(self, off=(0.0, 0.0), z: float | None = None, apex: float | None = None):
        self.off, self.z, self.apex = np.asarray(off, float), z, apex


class OffsetPolicy:
    """Firmware tripod + per-leg touchdown offsets (mode None: no offsets, the robot today)."""

    def __init__(self, scene: Scene, vx: float, mode: str | None, source: str = "truth", pose: str = "true",
                 planted: str = "phase"):
        """pose: "true" (the simulator's), "odom_imu" (hexapod.pose.LegOdometry with IMU tilt) or
        "ekf" (PoseEKF: feet, gyro heading, gravity tilt). Own-pose modes build the camera map
        with that pose (and its frame-to-frame noise) and plan through it; nothing from the
        truth after the start. Line hold as in terrain_walk: on for the true pose and ekf,
        off for odom_imu (its heading comes from the feet and cannot see a slip-turn)."""
        assert pose in ("true", "odom_imu", "ekf"), pose
        assert planted in ("phase", "contact", "loaded"), planted
        self.mode, self.vx, self.pose_src, self.planted_src = mode, vx, pose, planted
        self.contact = None
        self.m = model(scene)
        kw = {"pose_sigma": ODOM_POSE_SIGMA} if pose != "true" else {}
        self.mapper = CameraMapper(self.m, seed=scene.seed, **kw) if mode and source == "camera" else None
        terrain = self.mapper.map if self.mapper else TerrainHeight(scene.world, scene.seed) if mode else None
        self.planner = FootholdPlanner(terrain) if terrain is not None else None
        self.hold = LineHold() if mode and pose != "odom_imu" else None
        self.sens = Sensors(self.m, seed=scene.seed, imu=True) if pose != "true" else None
        self.est = LegOdometry(G) if pose == "odom_imu" else PoseEKF(G) if pose == "ekf" else None
        self.odom = np.zeros(3)                        # dead reckoning from the commanded twist (x, y, yaw)
        self.body_z = None
        self.est_pose = None
        self.q_t, self.t_upd, self.gyro = -1.0, None, []
        self.err_max = 0.0
        self.t_gait = 0.0
        self.h = 0.0                                   # ground level the body rides above (world z)
        self.cur = [Touchdown(z=0.0) for _ in range(6)]       # placement of the current/last stance
        self.prev = [Touchdown(z=0.0) for _ in range(6)]      # where the swinging leg lifted off
        self.tgt: list[Touchdown | None] = [None] * 6         # this swing's target, once planned
        self.swinging = [False] * 6
        self.queue: list[tuple[float, int, int, Touchdown]] = []
        self.swing_id = [0] * 6
        self.next_plan = 0.0
        self.q = None
        self.stats = {"planned": 0, "touchdowns": 0, "unreach": 0, "off_sum": 0.0, "off_max": 0.0}

    # --- gait geometry -------------------------------------------------------
    def _norm(self, cmd) -> np.ndarray:
        """m/s, rad/s -> the firmware's normalised twist."""
        k = DIVISOR * TAU
        return np.clip([cmd[0] * k / STRIDE, cmd[1] * k / STRIDE, cmd[2] * k / yaw_travel(STRIDE)], -1, 1)

    def _nominal(self, leg: int, lon: float, tw) -> np.ndarray:
        """Firmware footAt() xy, body frame."""
        a = tw[2] * yaw_travel(STRIDE) * lon
        c, s = np.cos(a), np.sin(a)
        hx, hy = HOME[leg, :2]
        return np.array([c * hx - s * hy + tw[0] * STRIDE * lon, s * hx + c * hy + tw[1] * STRIDE * lon])

    def _reach(self, leg: int, p_body: np.ndarray) -> bool:
        try:
            q = leg_ik(G, body_to_leg(G, leg, p_body))
        except ValueError:
            return False
        lim = G.limits
        return bool(np.all(q >= lim[:, 0]) and np.all(q <= lim[:, 1]))

    # --- planning ------------------------------------------------------------
    def _hub_yaw(self, d) -> tuple[np.ndarray, float]:
        """The pose the controller works with: true, or its own estimate."""
        if self.est is None:
            return d.qpos[:2].copy(), float(YAW(d))
        p = self.est_pose
        return p.t[:2].copy(), float(p.rpy[2])

    def _planted(self) -> list[int]:
        """Legs whose feet are planted and still, from the gait phase the servos are at
        (commanded phase minus PLANT_LAG), with PLANT_MARGIN of a step period trimmed at
        each end of the stance (the foot is still settling or about to lift)."""
        tg = self.t_gait - PLANT_LAG
        legs = [i for i in range(6) if 2.0 + PLANT_MARGIN <= rho(i, tg) <= 6.0 - PLANT_MARGIN]
        if self.planted_src == "phase" or self.contact is None:
            return legs
        ok = (Contact.LOADED,) if self.planted_src == "loaded" else (Contact.TOUCH, Contact.LOADED)
        return [i for i in legs if int(self.contact[i]) in ok]

    def _estimate(self, t: float, d) -> None:
        """Sensors -> own pose estimate, at each new servo position read."""
        obs = self.sens.update(d)
        self.contact = obs.contact
        if obs.gyro is not None:
            self.gyro.append(obs.gyro)
        if self.body_z is None:
            self.body_z = float(d.qpos[2])             # start height: the one thing taken from the start state
        if obs.q_t != self.q_t:
            self.q_t = obs.q_t
            down = self._planted()
            tilt = tilt_from_quat(obs.quat) if obs.quat is not None else None
            bz = self.body_z + self.h
            if isinstance(self.est, PoseEKF):
                dt_u = 0.0 if self.t_upd is None else t - self.t_upd
                gyro = np.mean(self.gyro, axis=0) if self.gyro else None
                self.est_pose = self.est.update(obs.q, down, self.odom, bz, tilt, gyro, dt_u)
                self.gyro, self.t_upd = [], t
            else:
                self.est_pose = self.est.update(obs.q, down, self.odom, bz, tilt)
        if self.est_pose is not None and obs.quat is not None:
            self.est_pose = self.est_pose.with_tilt(tilt_from_quat(obs.quat))
        self.obs_q = obs.q
        if self.est_pose is not None:
            self.err_max = max(self.err_max, float(np.hypot(*(self.est_pose.t[:2] - d.qpos[:2]))))

    def _plan(self, t: float, d, tw) -> None:
        hub, yaw = self._hub_yaw(d)
        c, s = np.cos(yaw), np.sin(yaw)
        R = np.array([[c, -s], [s, c]])
        v_body = np.array([tw[0], tw[1]]) * STRIDE / (DIVISOR * TAU)
        for leg in range(6):
            f = swing_frac(rho(leg, self.t_gait))
            if f is None or f > SWING_LOCK:
                continue
            dt_td = (1.0 - f) * DIVISOR * TAU
            hub_td = hub + R @ (v_body * dt_td)
            nom = self._nominal(leg, 0.5, tw)
            nom_w = hub_td + R @ nom
            z_lo = self.prev[leg].z if self.prev[leg].z is not None else self.h
            stroke = np.array([tw[0], tw[1]]) * STRIDE                 # body-frame sweep over the stance

            def ok(p, leg=leg, hub_td=hub_td, nom=nom, stroke=stroke):
                off = R.T @ (p[:2] - hub_td) - nom
                if np.any(np.abs(off) > MAX_OFFSET):
                    return False
                dz = (p[2] - self.h) if self.mode != "xy" else 0.0
                for b in (nom + off, nom + off - stroke):              # touchdown and lift-off
                    if not self._reach(leg, np.array([b[0], b[1], HOME[leg, 2] + dz])):
                        return False
                return True
            xy, z, _ = self.planner.choose(nom_w, z_lo, ok)
            if np.isnan(z):
                continue
            off = R.T @ (xy - hub_td) - nom
            lo_w = hub + R @ (self._nominal(leg, -0.5, tw) + self.prev[leg].off)
            ground = self.planner.terrain.path_max(np.array([lo_w[0], lo_w[1], z_lo]), xy,
                                                   self.planner.cfg.foot_margin)
            apex = float(np.nanmax([ground, z, z_lo]) + self.planner.cfg.clearance
                         + self.planner.cfg.sigma_clear * self.planner.terrain.sigma(*xy))
            self.queue.append((t + LINK_LATENCY, leg, self.swing_id[leg], Touchdown(off, float(z), apex)))

    # --- control tick --------------------------------------------------------
    def __call__(self, t: float, d) -> np.ndarray:
        dt = 1.0 / CTRL_HZ
        if self.est is not None:
            self._estimate(t, d)
        cmd = np.array([self.vx, 0.0, 0.0])
        if self.hold is not None:
            hub, yaw = self._hub_yaw(d)
            cmd = self.hold(cmd, (hub[0], hub[1], yaw))
        tw = self._norm(cmd)
        v = np.array([tw[0], tw[1]]) * STRIDE / (DIVISOR * TAU)
        c, s_ = np.cos(self.odom[2]), np.sin(self.odom[2])
        self.odom += dt * np.array([c * v[0] - s_ * v[1], s_ * v[0] + c * v[1],
                                    tw[2] * yaw_travel(STRIDE) / (DIVISOR * TAU)])
        if self.mapper is not None:
            if self.est is None:
                self.mapper.update(t, d)
            else:
                self.mapper.update(t, d, self.est_pose, self.obs_q)
        if self.planner is not None and t >= self.next_plan - 1e-9:
            self._plan(t, d, tw)
            self.next_plan += 1.0 / PLAN_HZ
        while self.queue and self.queue[0][0] <= t + 1e-9:
            _, leg, sid, td = self.queue.pop(0)
            f = swing_frac(rho(leg, self.t_gait))
            if sid == self.swing_id[leg] and f is not None and f <= SWING_LOCK:
                self.tgt[leg] = td
        self.t_gait += dt

        feet = HOME.copy()
        use_z = self.mode in ("xyz", "apex")
        for leg in range(6):
            r = rho(leg, self.t_gait)
            f = swing_frac(r)
            lon, lift = leg_state(leg, self.t_gait, TAU)
            if f is not None and not self.swinging[leg]:            # lift-off
                self.swinging[leg], self.prev[leg], self.tgt[leg] = True, self.cur[leg], None
                self.swing_id[leg] += 1
            elif f is None and self.swinging[leg]:                  # touchdown
                self.swinging[leg] = False
                td = self.tgt[leg] or Touchdown(z=self.h)
                self.cur[leg] = td
                self.stats["touchdowns"] += 1
                if self.tgt[leg] is not None:
                    n = float(np.hypot(*td.off))
                    self.stats["planned"] += 1
                    self.stats["off_sum"] += n
                    self.stats["off_max"] = max(self.stats["off_max"], n)
            xy = self._nominal(leg, lon, tw)
            if f is None:
                off, z, h_lift = self.cur[leg].off, self.cur[leg].z, 0.0
            else:
                a, b = self.prev[leg], self.tgt[leg] or Touchdown(z=self.h)
                u = smooth((f - 0.25) / 0.5)                         # the firmware travels on 7 -> 1
                off = a.off + (b.off - a.off) * u
                za, zb = (a.z if a.z is not None else self.h), (b.z if b.z is not None else self.h)
                z = za + (zb - za) * u
                h_lift = STEP_H
                if self.mode == "apex" and b.apex is not None:
                    h_lift = max(STEP_H, b.apex - 0.5 * (za + zb))
            feet[leg, :2] = xy + off
            dz = (z - self.h) if (use_z and z is not None) else 0.0
            feet[leg, 2] = HOME[leg, 2] + dz + h_lift * lift
        if use_z:                                                    # body rides above the planted feet
            planted = [self.cur[i].z for i in range(6) if not self.swinging[i] and self.cur[i].z is not None]
            if planted:
                step = float(np.clip(np.mean(planted) - self.h, -HEIGHT_RATE * dt, HEIGHT_RATE * dt))
                self.h += step
                feet[:, 2] -= step
        q = np.zeros((6, 3)) if self.q is None else self.q.copy()
        lim = G.limits
        for leg in range(6):
            try:
                q[leg] = np.clip(leg_ik(G, body_to_leg(G, leg, feet[leg])), lim[:, 0], lim[:, 1])
            except ValueError:                                       # out of reach: hold the leg
                self.stats["unreach"] += 1
        self.q = q
        return q


def make(scene: Scene, vx: float, controller: str):
    if controller == "executor":
        return terrain_policy(scene, vx, "camera")
    if controller == "executor_ekf":
        return terrain_policy(scene, vx, "ekf")
    return OffsetPolicy(scene, vx, MODE[controller], "camera" if controller.startswith("cam") else "truth",
                        POSE.get(controller, "true"), PLANTED.get(controller, "phase"))


def evaluate(job: tuple) -> dict:
    scene, vx, controller = job
    m = model(scene)
    feats = features(scene)
    goal = max([f.pos[0] + max(f.size[:2]) for f in feats] + [1.0]) + PAST
    tipped, wide = [], [0.0]

    def until(d):
        wide[0] = max(wide[0], abs(d.qpos[1]))
        if tilt_deg(d) > TIP_DEG:
            tipped.append(True)
            return True
        return d.qpos[0] >= goal
    pol = make(scene, vx, controller)
    res = rollout(m, pol, 3 * goal / vx, settle=0.0, probes=[Tilt()], fall_z=None, until=until)
    x = float(res["x"])
    outcome = ("fell" if tipped else "off_course" if wide[0] > OFF_COURSE else
               "crossed" if x >= goal else "stuck")
    row = {"controller": controller, "world": scene.world, "seed": scene.seed, "vx": vx, "outcome": outcome,
           "x": round(x, 3), "goal": round(goal, 3), "drift": round(wide[0], 3), "max_tilt": round(res["tilt"], 1),
           "t": round(res["t"], 2), "v_avg": round(x / res["t"], 4)}
    st = getattr(pol, "stats", None)
    if st is not None:
        row.update(touchdowns=st["touchdowns"], planned=st["planned"], unreach=st["unreach"],
                   off_mean_mm=round(1000 * st["off_sum"] / max(st["planned"], 1), 1),
                   off_max_mm=round(1000 * st["off_max"], 1))
        if pol.est is not None:
            row["pose_err_max_mm"] = round(1000 * pol.err_max, 1)
    else:
        ex = pol.executor
        row.update(planned=ex.counts.get("planned"), misses=ex.counts.get("misses"))
    return row


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--worlds", nargs="+", default=list(WORLDS))
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--speeds", type=float, nargs="+", default=[0.05, 0.10])
    ap.add_argument("--controllers", nargs="+", default=list(CONTROLLERS), choices=CONTROLLERS)
    ap.add_argument("--out", default="results/touchdown_offsets.csv")
    a = ap.parse_args()
    jobs = [(Scene(world=w, seed=s), v, c) for c, w, v, s in product(a.controllers, a.worlds, a.speeds, range(a.seeds))]
    rows = run_many(evaluate, jobs, chunksize=1)
    out = ROOT / a.out
    write_rows(out, rows, worlds=a.worlds, seeds=a.seeds, speeds=a.speeds, controllers=a.controllers,
               tau=TAU, stride=STRIDE, step_h=STEP_H, max_offset=MAX_OFFSET)

    agg = defaultdict(list)
    for r in rows:
        agg[(r["world"], r["vx"], r["controller"])].append(r)
    order = lambda k: (WORLDS.index(k[0]) if k[0] in WORLDS else 99, k[1], CONTROLLERS.index(k[2]))
    print(f"{'world':11s} {'vx':>5s} {'controller':9s} crossed  v_avg  tilt  offset mean/max mm  outcomes")
    for k in sorted(agg, key=order):
        rs = agg[k]
        n = sum(r["outcome"] == "crossed" for r in rs)
        off = (f"{np.mean([r['off_mean_mm'] for r in rs]):5.1f} / {max(r['off_max_mm'] for r in rs):4.1f}"
               if "off_mean_mm" in rs[0] and k[2] != "fw" else " " * 12)
        print(f"{k[0]:11s} {k[1]:5.2f} {k[2]:9s} {n:3d}/{len(rs):<3d} {np.mean([r['v_avg'] for r in rs]):6.3f} "
              f"{max(r['max_tilt'] for r in rs):5.1f}  {off}        " + " ".join(r["outcome"] for r in rs))
    print(f"wrote {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
