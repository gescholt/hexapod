"""Step executor without the simulator: plans are followed only for the right swing and while
fresh, landing latches on contact, misses and stale sensors are handled, odometry integrates."""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.contact import Contact  # noqa: E402
from hexapod.footholds import Foothold, FootholdPlan  # noqa: E402
from hexapod.step_executor import StepExecutor  # noqa: E402

DT, V = 0.01, 0.05


def ground_contact(ex: StepExecutor, ground: float = 0.0, lag: int = 0, hist=None) -> np.ndarray:
    """Synthetic sensor: TOUCH when the commanded foot is at or below `ground`, else AIR,
    reported `lag` ticks late."""
    now = np.array([Contact.LOADED if leg.cmd[2] <= ground + 1e-9 else Contact.AIR for leg in ex.legs])
    if hist is None:
        return now
    hist.append(now)
    return hist[max(0, len(hist) - 1 - lag)]


def in_stance(ex, leg=3):
    """Step on until `leg` is planted (not swinging), so the next swing is still to come:
    the tests below must not depend on where the gait table's period puts it at a given time."""
    hist = []
    while ex.legs[leg].swinging or not ex.legs[leg].landed:
        ex.step(DT, (V, 0, 0), ground_contact(ex, hist=hist), None)
    return ex


def walk(ex, seconds, plan_fn=None, sensor=ground_contact, cmd=(V, 0, 0), **kw):
    hist = []
    for _ in range(int(round(seconds / DT))):
        plan = plan_fn(ex) if plan_fn else None
        ex.step(DT, cmd, sensor(ex, hist=hist, **kw) if sensor else None, plan)
    return ex


def test_odometry_and_default_steps():
    ex = walk(StepExecutor(speed=V), 20.0)
    # speed ramps up over one period, then holds: x = V * (t - T/2)
    assert ex.odom[0] == pytest.approx(V * (20.0 - ex.band.period / 2), abs=0.005)
    assert ex.counts["misses"] == 0
    assert ex.counts["ik_misses"] <= 5          # first rear-leg stance from the neutral start pose
    assert all(leg.swing >= 7 for leg in ex.legs)
    assert all(abs(leg.planted[2]) < 0.005 for leg in ex.legs)     # flat ground, contact at z = 0


def test_plan_is_followed_for_the_named_swing_only():
    ex = in_stance(walk(StepExecutor(speed=V), 6.0))
    st = ex.plan_state()[3]
    target = np.array(st.nominal) + [-0.015, -0.015, 0.0]
    assert ex.reachable(3, target, st.t_touchdown - ex.t)
    good = Foothold(3, st.next_swing, target[0], target[1], 0.0)
    wrong = Foothold(3, st.next_swing + 1, target[0] + 0.03, target[1], 0.0)
    for f in (wrong, good):
        e = in_stance(walk(StepExecutor(speed=V), 6.0))
        plan = FootholdPlan(stamp=e.t, footholds={3: f}, ttl=10.0)
        n0 = e.legs[3].swing
        while e.legs[3].swing == n0 or not e.legs[3].landed:
            e.step(DT, (V, 0, 0), ground_contact(e), plan)
        landed = e.legs[3].planted[:2]
        if f is good:
            assert landed == pytest.approx(target[:2], abs=1e-6)
        else:
            assert np.linalg.norm(landed - target[:2]) > 0.01   # default foothold, not the plan's


def test_stale_plan_is_ignored():
    e = in_stance(walk(StepExecutor(speed=V), 6.0))
    st = e.plan_state()[3]
    target = np.array(st.nominal) + [0.02, 0.0, 0.0]
    plan = FootholdPlan(stamp=e.t - 1.0, footholds={3: Foothold(3, st.next_swing, *target[:2], 0.0)}, ttl=0.5)
    n0 = e.legs[3].swing
    while e.legs[3].swing == n0 or not e.legs[3].landed:
        e.step(DT, (V, 0, 0), ground_contact(e), plan)
    assert np.linalg.norm(e.legs[3].planted[:2] - target[:2]) > 0.01


def test_far_target_is_pulled_back():
    e = in_stance(walk(StepExecutor(speed=V), 6.0))
    st = e.plan_state()[3]
    target = np.array(st.nominal) + [0.2, 0.0, 0.0]
    plan = FootholdPlan(stamp=e.t, footholds={3: Foothold(3, st.next_swing, *target[:2], 0.0)}, ttl=10.0)
    n0 = e.legs[3].swing
    while e.legs[3].swing == n0 or not e.legs[3].landed:
        e.step(DT, (V, 0, 0), ground_contact(e), plan)
    assert e.counts["pulled_back"] + e.counts["unreachable"] >= 1
    assert np.linalg.norm(e.legs[3].planted[:2] - np.array(st.nominal[:2])) <= e.cfg.max_offset + 1e-6


def test_landing_finds_lower_ground():
    """Ground 15 mm below where the feet expect it: landing keeps going down and latches there."""
    ex = walk(StepExecutor(speed=V), 10.0, ground=-0.015)
    assert ex.counts["misses"] == 0
    assert np.median([leg.planted[2] for leg in ex.legs]) == pytest.approx(-0.015, abs=0.004)


def test_missed_ground_is_counted():
    ex = walk(StepExecutor(speed=V), 8.0, ground=-0.2)              # nothing within reach
    assert ex.counts["misses"] > 0


def test_stuck_sensor_lands_open_loop():
    """A sensor stuck on LOADED never shows the foot leaving: don't latch on it."""
    ex = walk(StepExecutor(speed=V), 8.0, sensor=lambda ex, hist=None: np.full(6, Contact.LOADED))
    assert ex.counts["open_loop"] > 0 and ex.counts["misses"] == 0


def test_late_contact_overshoots_a_little():
    """Contact reported 6 ticks (60 ms) late: latched about land_speed * 60 ms too low."""
    ex = walk(StepExecutor(speed=V), 10.0, lag=6)
    z = np.median([leg.planted[2] for leg in ex.legs])
    assert -0.012 < z < 0.0


def test_one_leg_out_of_reach_does_not_freeze_the_others():
    """A planted foot dragged out of reach used to fail IK for all 18 joints, freezing the
    body while odometry ran on (the stall-and-lurch). Now that leg is pulled in and the
    other five keep their targets."""
    ex = walk(StepExecutor(speed=V), 3.0)
    i = next(k for k in ex.down())
    ex.legs[i].planted[:2] += [-0.25, 0.0]                  # far behind: out of reach
    ex.legs[i].cmd = ex.legs[i].planted.copy()
    q_before, misses = ex.q.copy(), ex.counts["ik_misses"]
    ex.step(DT, (V, 0, 0), ground_contact(ex), None)
    assert ex.counts["ik_misses"] == misses + 1
    moved = np.abs(ex.q - q_before).max(axis=1) > 1e-6
    assert moved[[k for k in range(6) if k != i and not ex.legs[k].landing]].all()


def test_clock_holds_until_the_landing_feet_latch():
    """Late contact (here 40 ticks): the gait clock and the body wait rather than lift a foot
    that would leave fewer than min_support latched; with min_support 0 they do not."""
    from hexapod.teleop import Band
    for k in (3, 0):
        ex = StepExecutor(band=Band(v=0.1, beta=0.55, period=1.5), speed=0.1)
        ex.cfg.min_support = k
        hist, fewest = [], 6
        for _ in range(int(6.0 / DT)):
            ex.step(DT, (0.1, 0, 0), ground_contact(ex, hist=hist, lag=40), None)
            fewest = min(fewest, len(ex.down()))
        if k:
            assert fewest >= k and ex.counts["held"] > 0
        else:
            assert fewest < 3 and ex.counts["held"] == 0


def test_hold_does_not_deadlock_a_tripod():
    """beta 0.5: the landing feet's swing ends at the tick the others lift; feet that touched
    down early must count as support, or the clock never moves again."""
    from hexapod.teleop import Band
    ex = StepExecutor(band=Band(v=0.08, beta=0.5, period=1.5), speed=0.08)
    hist = []
    for _ in range(int(6.0 / DT)):
        ex.step(DT, (0.08, 0, 0), ground_contact(ex, hist=hist, lag=10), None)
    assert ex.cycles > 6.0 / ex.band.period * 0.6 and ex.counts["held"] < 0.4 * 6.0 / DT


def test_reach_limit_keeps_straight_walking_and_scales_the_rest():
    """Straight walking at the band's speed is the reach budget, so it passes unscaled; a
    sideways or turning command beyond what the band can reach is scaled as a whole (a
    curve keeps its radius), and the band chosen for a command fits it unscaled."""
    ex = StepExecutor(speed=0.1)
    v = ex.band.v
    assert np.allclose(ex.limit((v, 0, 0)), (v, 0, 0))
    assert np.allclose(ex.limit((-v, 0, 0)), (-v, 0, 0))
    side = ex.limit((0, v, 0))                      # middle legs reach 71 mm sideways vs 92 forward
    assert 0.5 * v < side[1] < 0.95 * v and side[0] == 0
    turn = ex.limit((0, 0, 0.8))                    # corner feet at 0.2 m/s
    assert 0.3 < turn[2] < 0.6
    curve = np.array((0.1, 0.0, 0.5))
    out = ex.limit(curve)
    assert ex.limit_scale < 1 and np.allclose(out, curve * ex.limit_scale)
    for cmd in [(0, 0, 0.3), (0, 0.04, 0), (0.05, 0, 0.3), (0.03, 0.03, 0.1)]:
        e = StepExecutor(cmd=cmd)
        assert np.allclose(e.limit(cmd), cmd), (cmd, e.band)
    # a turn in place gets a band for its feet, not the slowest one (it collapsed there)
    assert StepExecutor(cmd=(0, 0, 0.45)).band.v >= 0.1 - 1e-9


def test_turning_in_place_stays_in_reach():
    """A fast turn, limited, pulls feet in no more often than straight walking at the band's
    speed does (that budget itself runs the corner feet to their limit, hex-syo.22);
    unlimited it is several times worse."""
    from dataclasses import replace
    straight = walk(StepExecutor(speed=0.1), 8.0, cmd=(0.1, 0, 0)).counts["ik_misses"]
    ex = walk(StepExecutor(cmd=(0, 0, 0.8)), 8.0, cmd=(0, 0, 0.8))
    free = StepExecutor(cmd=(0, 0, 0.8), cfg=replace(ex.cfg, reach_limit=False))
    free = walk(free, 8.0, cmd=(0, 0, 0.8)).counts["ik_misses"]
    assert ex.counts["ik_misses"] <= straight + 10
    assert free > 3 * max(ex.counts["ik_misses"], 10)
    assert ex.counts["limited"] > 0 and ex.odom[2] > 0.3 * 8.0 - 0.6
