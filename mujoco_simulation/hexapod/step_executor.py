"""Step executor: the firmware-side gait that lands feet where a foothold plan says.

    ex = StepExecutor()
    q = ex.step(dt, (vx, vy, wz), contact_states, plan)     # 100 Hz; plan may be None

What it owns (what the firmware would keep under a foothold-plan protocol):
  - rhythm: duty factor, period and leg phases from the gait table band for the speed;
  - odometry: integrates its own commanded body motion (x, y, yaw) into the "odom" frame
    that foothold plans use; z = 0 is the ground at the start;
  - stance: a planted foot stays fixed in odom, so the body moves over it; body height
    follows the planted feet (mean ground under them + stance body height);
  - swing: from the lift-off point to the target (the plan's foothold for this swing, else
    the default one), rising first, travelling, descending to just above the expected
    ground, then lowering slowly until the foot's contact state reads TOUCH/LOADED; the
    foot is latched there. No contact by `extra_drop` below the expected ground: latched
    anyway and counted as a miss. A swing that never saw the sensor read "clear" ignores
    it and lands open loop (a stale LOADED must not latch a foot in the air);
  - limits: targets pulled back to max_offset from the default, IK with joint-limit clamping.

It sees only what the robot has: its own commands, the contact states (hexapod.contact)
and the plan. No MuJoCo here.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from .config import load_control
from .contact import clear, touching
from .footholds import RETARGET_UNTIL, FootholdPlan, LegPlanState
from .gait import metachronal
from .kinematics import Geometry, body_to_leg, leg_fk, leg_ik, leg_to_body, solve_ik, stance_feet
from .teleop import Band, load_bands

ROOT = Path(__file__).resolve().parent.parent


@dataclass
class ExecutorConfig:
    rise_until: float = 0.35
    travel: tuple = (0.25, 0.7)
    descend_until: float = 0.9
    land_window: float = 0.010
    land_speed: float = 0.08
    extra_drop: float = 0.030
    preload: float = 0.002
    clearance: float = 0.025
    min_apex_margin: float = 0.010
    max_offset: float = 0.060
    body_z_rate: float = 0.05
    level_gain: float = 0.25          # fraction of the support-plane tilt removed at each landing
    latch_measured: bool = True       # latch at the measured foot height (servo positions) when given
    use_contact: bool = True          # False: land open loop at the expected height
    min_support: int = 3              # hold the gait clock rather than lift a foot that would leave
                                      # fewer than this many latched feet (0 = never hold)
    min_overlap: float = 0.1          # s, default rhythm only from gait-table bands whose feet overlap
                                      # on the ground ((beta - 0.5) * period) at least this long
    reach_limit: bool = True          # scale commands to the reach budget of straight walking
    foot_speed_frac: float = 1.2      # and no foot faster than this x the band's speed

    @classmethod
    def load(cls, path: Path = ROOT / "config" / "control.yaml") -> "ExecutorConfig":
        c = yaml.safe_load(path.read_text())["step_executor"]
        mm = lambda k: c[k] / 1000  # noqa: E731
        return cls(c["rise_until"], tuple(c["travel"]), c["descend_until"], mm("land_window_mm"),
                   c["land_speed"], mm("extra_drop_mm"), mm("preload_mm"), mm("clearance_mm"),
                   mm("min_apex_margin_mm"), mm("max_offset_mm"), c["body_z_rate"], c["level_gain"],
                   min_support=int(c.get("min_support", 3)), min_overlap=float(c.get("min_overlap_s", 0.1)),
                   reach_limit=bool(c.get("reach_limit", True)),
                   foot_speed_frac=float(c.get("foot_speed_frac", 1.2)))


def foot_velocity(cmd, feet: np.ndarray) -> np.ndarray:
    """(n, 2) ground velocity of each foot relative to the body for body twist cmd =
    (vx, vy, wz); a stance foot moves the opposite way."""
    vx, vy, wz = cmd
    return np.c_[vx - wz * feet[:, 1], vy + wz * feet[:, 0]]


REACH_BINS = 36                      # directions over [0, pi): a stroke reaches both ways


class ReachTable:
    """Longest stance stroke each leg can make through its neutral point, per direction,
    within joint limits (with the IK margin) and with room to search down for the ground:
    the reach check the executor applies to footholds, over a straight stroke."""

    def __init__(self, ex: "StepExecutor"):
        self.ex = ex
        key = (ex.neutral.round(5).tobytes(), ex.g.limits.round(5).tobytes(),
               ex.control.ik.limit_margin, ex.cfg.extra_drop)
        self.L = _cached(key, self._build)           # ~0.3 s once per process

    def _ok(self, i: int, p: np.ndarray) -> bool:
        ex = self.ex
        return ex._reachable(i, ex.body_to_odom(p, (0.0, 0.0, 0.0), ex.h), (0.0, 0.0, 0.0), ex.h)

    def stroke(self, i: int, ang: float, iters: int = 11) -> float:
        d = np.array([np.cos(ang), np.sin(ang), 0.0])
        n, drop = self.ex.neutral[i], 0.5 * self.ex.cfg.extra_drop
        lo, hi = 0.0, 0.4
        for _ in range(iters):
            L = 0.5 * (lo + hi)
            good = all(self._ok(i, n + f * 0.5 * L * d - [0.0, 0.0, dz])
                       for f in (-1.0, -0.5, 0.5, 1.0) for dz in (0.0, drop))
            lo, hi = (L, hi) if good else (lo, L)
        return lo

    def _build(self) -> np.ndarray:
        angs = np.arange(REACH_BINS) * np.pi / REACH_BINS
        return np.array([[self.stroke(i, a) for a in angs] for i in range(6)])

    def __call__(self, ang: np.ndarray) -> np.ndarray:
        """Reachable stroke of each leg (6,) along directions ang (6,), interpolated."""
        x = (np.asarray(ang) % np.pi) / np.pi * REACH_BINS
        k = np.floor(x).astype(int) % REACH_BINS
        w = x - np.floor(x)
        rows = np.arange(6)
        return (1 - w) * self.L[rows, k] + w * self.L[rows, (k + 1) % REACH_BINS]


_REACH: dict = {}                    # per process: geometry and limits -> stroke table


def _cached(key, build):
    if key not in _REACH:
        _REACH[key] = build()
    return _REACH[key]


@dataclass
class Leg:
    planted: np.ndarray                       # odom xyz where the foot is (or was last) latched
    swinging: bool = False
    landed: bool = True                       # latched since the last lift-off
    swing: int = 0                            # lift-offs so far
    p0: np.ndarray = field(default_factory=lambda: np.zeros(3))
    p1: np.ndarray = field(default_factory=lambda: np.zeros(3))
    apex: float = 0.0
    z_land: float = 0.0                       # commanded height while landing
    landing: bool = False
    seen_clear: bool = False
    src: object = None                        # the plan foothold this swing follows (None = default)
    cmd: np.ndarray = field(default_factory=lambda: np.zeros(3))   # commanded foot, odom


def smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3 - 2 * x)


class StepExecutor:
    def __init__(self, g: Geometry | None = None, params: dict | None = None, band: Band | None = None,
                 cfg: ExecutorConfig | None = None, speed: float = 0.05, accel: float | None = None,
                 cmd=None):
        """band: gait rhythm; default = the gait-table band for `speed` (m/s), or, given a
        body twist `cmd`, the slowest band that takes it without the reach limit scaling it
        (command_speed: a turn or a sideways step needs a band too)."""
        self.g = g or Geometry.load()
        self.P = params or yaml.safe_load((ROOT / "model" / "params.yaml").read_text())
        self.control = load_control()
        self.cfg = cfg or ExecutorConfig.load()
        self.h = self.P["stance"]["body_height"]
        self.neutral = stance_feet(self.g, self.P["stance"]["foot_reach"], self.h)
        self.reach = ReachTable(self) if self.cfg.reach_limit else None
        if cmd is not None:
            speed = self.command_speed(cmd)
        if band is None:
            bands = load_bands()
            if self.cfg.min_support >= 3:
                # waiting for touchdown needs feet overlapping on the ground longer than contact
                # takes to read (median 50-60 ms, up to ~170 ms): with less (a tripod has none;
                # beta 0.55 at 1 s has 50 ms) the clock waits at nearly every step. The fastest
                # band left also caps the speed this executor is given a rhythm for.
                ok = [b for b in bands if (b.beta - 0.5) * b.period >= self.cfg.min_overlap - 1e-9]
                bands = ok or bands
            band = next((b for b in bands if b.v >= speed - 1e-9), bands[-1])
        self.band = band
        self.phase_off = np.array(metachronal(self.g, band.beta))
        # Start-up: every foot starts at neutral, whatever its phase. Ramping the speed up over
        # one cycle keeps the first stance stroke within half a stride, so no foot is dragged
        # past its reach before its first swing.
        self.accel = accel if accel is not None else max(speed, 0.02) / band.period
        # turning ramps at the same foot acceleration (outermost foot): at teleop's 1.5 rad/s^2 a
        # turn after a strafe reached full rate in 0.3 s and swept the planted feet out of reach
        r_max = float(np.max(np.hypot(self.neutral[:, 0], self.neutral[:, 1])))
        self.yaw_accel = min(self.accel / r_max, self.control.teleop["yaw_accel"])
        self.t = 0.0
        self.cycles = 0.0
        self.odom = np.zeros(3)                       # x, y, yaw
        self.body_z = self.h                          # odom z of the body (femur-axis plane)
        self.cmd = np.zeros(3)
        self.legs = [Leg(planted=np.array([*f[:2], 0.0])) for f in self.neutral]
        for leg in self.legs:
            leg.cmd = leg.planted.copy()
        self.q = solve_ik(self.g, self.neutral).q
        self.q_meas = None
        self.holding = False                          # the gait clock waited for touchdown this tick
        self.counts = dict(misses=0, open_loop=0, planned=0, pulled_back=0, unreachable=0, ik_misses=0,
                           clamps=0, held=0, limited=0)
        self.limit_scale = 1.0                        # last command scale from the reach limit

    # ---------------------------------------------------------------- command limit
    def _use(self, cmd) -> tuple[float, float]:
        """(fastest foot speed, largest foot speed / reachable stroke in its direction) for cmd."""
        u = foot_velocity(np.asarray(cmd, float), self.neutral)
        sp = np.linalg.norm(u, axis=1)
        if self.reach is None or sp.max() < 1e-12:
            return float(sp.max()), 0.0
        return float(sp.max()), float(np.max(sp / self.reach(np.arctan2(u[:, 1], u[:, 0]))))

    def command_speed(self, cmd) -> float:
        """The straight-walking speed equivalent to cmd: the band speed it needs. Straight
        walking at v puts every foot at speed v and uses v / (shortest forward reach) of the
        reach budget; a command needs a band at least as fast as that budget and as its
        fastest foot / foot_speed_frac."""
        sp, use = self._use(cmd)
        if self.reach is None:
            return sp
        return max(sp / self.cfg.foot_speed_frac, use * float(self.reach(np.zeros(6)).min()))

    def limit(self, target) -> np.ndarray:
        """target scaled (all three components alike, so a curve keeps its radius) until it
        fits the band: no foot faster than foot_speed_frac x band.v (the gait table validated
        swing distances, joint speeds and torques for straight strides at band.v; a turn at
        0.8 rad/s on the top band, feet at 2x, had the servos at stall 38% of the time), and no
        leg using more of its reach in the stroke direction than straight walking at band.v
        does (sideways the middle legs reach 71 mm, forward the corner legs 92 mm)."""
        tgt = np.asarray(target, float)
        v = self.command_speed(tgt) if self.reach is not None else 0.0
        self.limit_scale = 1.0 if v <= self.band.v + 1e-9 else self.band.v / v
        return tgt * self.limit_scale

    # ---------------------------------------------------------------- frames
    def _rot(self, yaw):
        c, s = np.cos(yaw), np.sin(yaw)
        return np.array([[c, -s], [s, c]])

    def odom_to_body(self, p: np.ndarray, pose=None, body_z=None) -> np.ndarray:
        x, y, yaw = self.odom if pose is None else pose
        bz = self.body_z if body_z is None else body_z
        xy = self._rot(yaw).T @ (np.asarray(p[:2]) - [x, y])
        return np.array([xy[0], xy[1], p[2] - bz])

    def body_to_odom(self, p: np.ndarray, pose=None, body_z=None) -> np.ndarray:
        x, y, yaw = self.odom if pose is None else pose
        bz = self.body_z if body_z is None else body_z
        xy = self._rot(yaw) @ np.asarray(p[:2]) + [x, y]
        return np.array([xy[0], xy[1], p[2] + bz])

    def _predict_pose(self, dt: float) -> np.ndarray:
        """Body pose after dt at the current command (constant twist)."""
        x, y, yaw = self.odom
        vx, vy, wz = self.cmd
        n = max(1, int(np.ceil(abs(dt) / 0.05)))
        h = dt / n
        for _ in range(n):
            c, s = np.cos(yaw), np.sin(yaw)
            x += (c * vx - s * vy) * h
            y += (s * vx + c * vy) * h
            yaw += wz * h
        return np.array([x, y, yaw])

    # ---------------------------------------------------------------- timing
    def _s(self, i: int, cycles: float | None = None) -> float:
        return ((self.cycles if cycles is None else cycles) + self.phase_off[i]) % 1.0

    def _time_to_phase(self, i: int, target: float) -> float:
        """Seconds until leg i next reaches phase `target` (cycle fraction)."""
        return ((target - self._s(i)) % 1.0) * self.band.period

    def nominal(self, i: int, dt_ahead: float) -> np.ndarray:
        """Default touchdown point (odom) for leg i if it lands dt_ahead from now: the neutral
        foot shifted half a stance stroke forward, at the body pose predicted then."""
        f0 = self.neutral[i]
        vx, vy, wz = self.cmd
        vel = np.array([vx - wz * f0[1], vy + wz * f0[0]])
        half = 0.5 * vel * self.band.beta * self.band.period
        pose = self._predict_pose(dt_ahead)
        p = self.body_to_odom(np.array([f0[0] + half[0], f0[1] + half[1], 0.0]), pose, 0.0)
        p[2] = self.legs[i].planted[2]                      # expect locally flat ground
        return p

    def down(self) -> set[int]:
        """Legs whose feet are latched on the ground and not lifting (for leg odometry)."""
        return {i for i, leg in enumerate(self.legs) if leg.landed and not leg.swinging}

    def plan_state(self) -> list[LegPlanState]:
        beta, T = self.band.beta, self.band.period
        out = []
        for i, leg in enumerate(self.legs):
            s = self._s(i)
            if leg.swinging:
                u = (s - beta) / (1 - beta)
                t_lo, t_td = self.t - u * (1 - beta) * T, self.t + (1 - u) * (1 - beta) * T
                out.append(LegPlanState(i, True, leg.swing, t_lo, t_td, tuple(leg.p0), tuple(leg.p1),
                                        u < RETARGET_UNTIL))
            else:
                dt_lo = self._time_to_phase(i, beta)
                dt_td = dt_lo + (1 - beta) * T
                out.append(LegPlanState(i, False, leg.swing + 1, self.t + dt_lo, self.t + dt_td,
                                        tuple(leg.planted), tuple(self.nominal(i, dt_td)), True))
        return out

    # ---------------------------------------------------------------- targets
    def reachable(self, i: int, p_odom: np.ndarray, dt_ahead: float = 0.0) -> bool:
        """Can leg i stand on odom point p from touchdown dt_ahead from now until its lift-off
        one stance later (body pose predicted at the current command, body height as now),
        within joint limits? Published to planners too."""
        stance = self.band.beta * self.band.period
        low = np.asarray(p_odom, float) - [0.0, 0.0, 0.5 * self.cfg.extra_drop]   # room to search down
        return (self._reachable(i, low, self._predict_pose(dt_ahead), self.body_z)
                and all(self._reachable(i, p_odom, self._predict_pose(dt_ahead + k * stance), self.body_z)
                        for k in (0.0, 0.5, 1.0)))

    def _reachable(self, i: int, p_odom: np.ndarray, pose, body_z) -> bool:
        try:
            q = leg_ik(self.g, body_to_leg(self.g, i, self.odom_to_body(p_odom, pose, body_z)))
        except ValueError:
            return False
        lim = self.g.limits
        m = self.control.ik.limit_margin
        return bool(np.all(q >= lim[:, 0] + m) and np.all(q <= lim[:, 1] - m))

    def _target(self, i: int, plan: FootholdPlan | None, dt_td: float, nominal: np.ndarray):
        """(target xyz, apex or None) for leg i's current swing."""
        leg = self.legs[i]
        f = plan.for_swing(i, leg.swing, self.t) if plan is not None else None
        leg.src = f
        if f is None:
            return nominal, None
        p = np.array([f.x, f.y, f.z])
        off = p[:2] - nominal[:2]
        n = np.linalg.norm(off)
        if n > self.cfg.max_offset:
            p[:2] = nominal[:2] + off * self.cfg.max_offset / n
            self.counts["pulled_back"] += 1
        if not self.reachable(i, p, dt_td):
            self.counts["unreachable"] += 1
            return nominal, None
        return p, f.apex

    def _start_swing(self, i: int, plan):
        leg, c = self.legs[i], self.cfg
        leg.swing += 1
        leg.swinging, leg.landed, leg.landing, leg.seen_clear = True, False, False, False
        leg.p0 = leg.planted.copy()
        dt_td = (1 - self.band.beta) * self.band.period
        self._retarget(i, plan, dt_td)
        self.counts["planned"] += int(leg.src is not None)

    def _retarget(self, i, plan, dt_td):
        leg, c = self.legs[i], self.cfg
        nominal = self.nominal(i, dt_td)
        nominal[2] = leg.p0[2]
        p1, apex = self._target(i, plan, dt_td, nominal)
        leg.p1 = np.asarray(p1, float)
        top = max(leg.p0[2], leg.p1[2])
        leg.apex = top + c.clearance if apex is None else max(apex, top + c.min_apex_margin)

    def _measured_z(self, i: int) -> float | None:
        """Odom height of foot i from the measured joint angles (None without them). Taken
        in the executor's level body frame, so body tilt leaks in; levelling bounds it."""
        if self.q_meas is None:
            return None
        return float(leg_to_body(self.g, i, leg_fk(self.g, self.q_meas[i]))[2] + self.body_z)

    def _latch(self, leg: Leg, z: float, miss: bool = False):
        leg.planted = np.array([leg.cmd[0], leg.cmd[1], z])
        leg.cmd = leg.planted.copy()
        leg.landed, leg.landing = True, False
        if miss:
            self.counts["misses"] += 1
        self._level()

    def _level(self):
        """Support-plane levelling. Latched heights carry small errors (contact is detected
        late) and nothing else pulls them back, so the plane through them random-walks into
        a tilt the body then follows until the rear legs run out of reach. Remove part of
        that tilt (about the body centre) at each landing; a foot really on a block keeps
        most of its height because only the fitted slope is touched, a little at a time."""
        P = np.array([leg.planted for leg in self.legs])
        A = np.c_[np.ones(6), P[:, 0] - self.odom[0], P[:, 1] - self.odom[1]]
        _, b, c = np.linalg.lstsq(A, P[:, 2], rcond=None)[0]
        k = self.cfg.level_gain
        for leg in self.legs:
            corr = k * (b * (leg.planted[0] - self.odom[0]) + c * (leg.planted[1] - self.odom[1]))
            leg.planted[2] -= corr
            if not leg.swinging and not leg.landing:
                leg.cmd[2] = leg.planted[2]

    def _hold(self, dt: float) -> bool:
        """Wait for touchdown: True when advancing the clock by dt would lift a foot while
        fewer than min_support others stay latched (landings run late: contact reads
        50-170 ms after touchdown). Then the clock and the commanded body motion stand still
        this tick while landings go on. Without it up to 15% of the time fewer than 3 feet
        carry the robot at 0.1-0.15 m/s."""
        k = self.cfg.min_support
        if k <= 0:
            return False
        beta, nxt = self.band.beta, self.cycles + dt / self.band.period
        lifting = {i for i, leg in enumerate(self.legs)
                   if not leg.swinging and self._s(i) < beta <= self._s(i, nxt)}
        if not lifting:
            return False
        # every latched foot carries the robot, including one that touched down before its
        # swing time ran out: at beta 0.5 (tripod) the landing feet finish their swing at the
        # very tick the others lift, so counting only down() froze the clock for good
        support = {i for i, leg in enumerate(self.legs) if leg.landed}
        return len(support - lifting) < k

    # ---------------------------------------------------------------- the tick
    def step(self, dt: float, target, contact=None, plan: FootholdPlan | None = None,
             q_meas: np.ndarray | None = None) -> np.ndarray:
        """Advance dt with body velocity command `target` = (vx, vy, wz), the latest contact
        states (6, hexapod.contact values; None = no sensors), the latest plan, and the
        latest measured joint angles (servo present positions, 18 values; optional)."""
        c, beta, T = self.cfg, self.band.beta, self.band.period
        self.q_meas = None if q_meas is None else np.asarray(q_meas).reshape(6, 3)
        tgt = self.limit(target)
        self.counts["limited"] += int(self.limit_scale < 1.0 - 1e-6)
        lim = np.array([self.accel, self.accel, self.yaw_accel]) * dt
        self.cmd += np.clip(tgt - self.cmd, -lim, lim)
        self.t += dt
        self.holding = self._hold(dt)
        if not self.holding:
            self.odom = self._predict_pose(dt)
            self.cycles += dt / T
        else:
            self.counts["held"] += 1
        touch = touching(contact) if contact is not None else np.zeros(6, bool)
        clr = clear(contact) if contact is not None else np.zeros(6, bool)
        sensing = c.use_contact and contact is not None

        for i, leg in enumerate(self.legs):
            s = self._s(i)
            in_swing = s >= beta
            if in_swing and not leg.swinging:
                self._start_swing(i, plan)
            if not in_swing and leg.swinging:
                leg.swinging = False                         # swing time over; may still be landing
                if not leg.landed:
                    leg.landing = True
                    leg.cmd[:2] = leg.p1[:2]
            if leg.swinging:
                u = (s - beta) / (1 - beta)
                if u < RETARGET_UNTIL and plan is not None:
                    f = plan.for_swing(i, leg.swing, self.t)
                    if f is not None and f != leg.src:
                        self._retarget(i, plan, (1 - u) * (1 - beta) * T)
                leg.seen_clear |= bool(clr[i])
                a, b = c.travel
                w = smoothstep((u - a) / (b - a))
                leg.cmd[:2] = leg.p0[:2] + w * (leg.p1[:2] - leg.p0[:2])
                z_land = leg.p1[2] + c.land_window
                if u < c.rise_until:
                    leg.cmd[2] = leg.p0[2] + (leg.apex - leg.p0[2]) * np.sin(0.5 * np.pi * u / c.rise_until)
                elif u < b:
                    leg.cmd[2] = leg.apex
                elif u < c.descend_until:
                    k = smoothstep((u - b) / (c.descend_until - b))
                    leg.cmd[2] = leg.apex + k * (z_land - leg.apex)
                elif not leg.landed:
                    if not leg.landing:
                        leg.landing, leg.z_land = True, z_land
            if leg.landing and not leg.landed:
                if sensing and not leg.seen_clear:           # sensor never saw the lift: don't trust it
                    self.counts["open_loop"] += 1
                    self._latch(leg, leg.p1[2])
                elif sensing and touch[i]:
                    # Contact shows 0-170 ms late, so the commanded height has overshot the
                    # real ground by up to ~14 mm, differently per foot: latched there, the
                    # planted legs push into the floor against each other (servos at stall).
                    # The measured joint angles say where the foot actually stopped.
                    zm = self._measured_z(i) if c.latch_measured else None
                    z = leg.cmd[2] if zm is None else float(np.clip(zm, leg.cmd[2], leg.cmd[2] + c.land_window))
                    self._latch(leg, z - c.preload)
                elif not sensing and leg.cmd[2] <= leg.p1[2] + 1e-9:
                    self._latch(leg, leg.p1[2])
                else:
                    leg.z_land -= c.land_speed * dt
                    floor = leg.p1[2] - (c.extra_drop if sensing else 0.0)
                    leg.cmd[2] = max(leg.z_land, floor)
                    if leg.z_land <= floor:
                        self._latch(leg, floor, miss=sensing)
            if not leg.swinging and leg.landed:
                leg.cmd = leg.planted.copy()

        # body height follows the ground under the latched feet
        ground = np.mean([leg.planted[2] for leg in self.legs])
        dz = np.clip(ground + self.h - self.body_z, -c.body_z_rate * dt, c.body_z_rate * dt)
        self.body_z += dz

        feet = np.array([self.odom_to_body(leg.cmd) for leg in self.legs])
        ik = self.control.ik
        try:
            res = solve_ik(self.g, feet, None, mode=ik.joint_limit_mode, margin=ik.limit_margin)
        except ValueError:
            # One foot out of reach must not freeze the other five: keeping all 18 joint
            # targets stalled the body while odometry ran on (the stall-and-lurch), and the
            # planted feet drifted further out of reach until the stuck leg lifted.
            self.counts["ik_misses"] += 1
            try:
                res = solve_ik(self.g, self._pull_in(feet), None, mode=ik.joint_limit_mode,
                               margin=ik.limit_margin)
            except ValueError:
                return self.q
        self.q = res.q
        self.counts["clamps"] += int(res.clamped.any())
        return self.q

    def _pull_in(self, feet: np.ndarray, iters: int = 8) -> np.ndarray:
        """Body-frame foot targets with each unreachable one moved towards its neutral
        stance point (bisection) until it is reachable; the others unchanged."""
        out = np.array(feet, float)
        for i, f in enumerate(out):
            if self._reach_ok(i, f):
                continue
            a_ok, a_bad, n = 0.0, 1.0, self.neutral[i]
            for _ in range(iters):
                a = 0.5 * (a_ok + a_bad)
                if self._reach_ok(i, n + a * (f - n)):
                    a_ok = a
                else:
                    a_bad = a
            out[i] = n + a_ok * (f - n)
        return out

    def _reach_ok(self, i: int, p_body: np.ndarray) -> bool:
        try:
            leg_ik(self.g, body_to_leg(self.g, i, p_body))
        except ValueError:
            return False
        return True
