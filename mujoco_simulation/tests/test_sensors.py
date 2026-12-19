"""Sensor model: the robot's view at its own rates. Contact state machine behaviour, servo
quantisation and read rates, and how late touchdown and lift-off show while walking."""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.teleop import TeleopController  # noqa: E402
from sim.rollout import rollout  # noqa: E402
from sim.scene import Scene, model  # noqa: E402
from sim.sensors import Contact, ContactEstimator, EstimatorParams, Sensors, sensed_policy  # noqa: E402

P = EstimatorParams(near=1000, touch=100, load=400, debounce=2, stale_ms=200)


def est():
    return ContactEstimator(P, np.zeros(6))


# ---------------------------------------------------------------- state machine (one foot)
def feed(e, samples, t0=0.0, dt=20.0):
    for k, (prox, pres) in enumerate(samples):
        e.update(0, prox, pres, t0 + k * dt)
    return Contact(e.state[0])


def test_single_spike_does_not_assert_contact():
    e = est()
    assert feed(e, [(0, 500), (0, 0), (0, 500), (0, 0)]) == Contact.AIR


def test_touchdown_sequence_and_debounce():
    e = est()
    assert feed(e, [(2000, 0)]) == Contact.NEAR
    assert feed(e, [(2000, 200)], 20) == Contact.NEAR        # one sample over touch: not yet
    assert feed(e, [(2000, 200)], 40) == Contact.TOUCH
    assert feed(e, [(2000, 500), (2000, 500)], 60) == Contact.LOADED


def test_release_needs_the_ground_to_be_far():
    e = est()
    feed(e, [(2000, 500)] * 3)
    assert feed(e, [(2000, 0)] * 4, 60) == Contact.LOADED    # unloaded but still near: holds
    assert feed(e, [(0, 0)] * 2, 140) == Contact.RELEASE
    assert feed(e, [(0, 0)], 180) == Contact.AIR


def test_baseline_tracks_only_while_unloaded():
    e = est()
    feed(e, [(0, 50)] * 10)
    assert e.baseline[0] == 10                                # drifted 1 count per update
    feed(e, [(2000, 600)] * 2, 200)                           # NEAR on the first sample still tracks
    assert e.state[0] == Contact.LOADED
    b = e.baseline[0]
    feed(e, [(2000, 600)] * 10, 240)
    assert e.baseline[0] == b                                 # frozen while bearing weight


def test_silence_goes_stale():
    e = est()
    feed(e, [(2000, 500)] * 3)
    e.tick(40 + 199)
    assert e.state[0] == Contact.LOADED
    e.tick(40 + 200)
    assert e.state[0] == Contact.STALE


# ---------------------------------------------------------------- in the sim
def run(vx=0.1, seconds=8.0, world="flat", seed=0):
    m = model(Scene(world=world))
    sens, log, ctl = Sensors(m, seed=seed), [], TeleopController()
    rollout(m, sensed_policy(lambda t, o: ctl.step(0.01, (vx if t > 1 else 0.0, 0, 0)), sens, log), seconds,
            settle=0.0)
    return sens, log


@pytest.fixture(scope="module")
def walk():
    return run(seconds=12.0)      # >15 touchdowns and lift-offs with 2 s gait cycles


def test_standing_reads(walk):
    sens, log = walk
    obs, truth = log[60]                                       # standing, t = 0.6 s
    assert (obs.contact == Contact.LOADED).all()
    assert np.abs(obs.q - truth["q"]).max() <= sens.tick_rad / 2 + 1e-9
    assert np.allclose(obs.q / sens.tick_rad, np.round(obs.q / sens.tick_rad))


def test_load_is_round_robin(walk):
    _, log = walk
    lt = np.array([o.load_t for o, _ in log])
    # every servo's load refreshed every 18 dxl cycles = 0.36 s, never faster
    last = lt[-1]
    assert np.ptp(last) == pytest.approx(0.34, abs=0.011)
    gaps = np.diff(np.unique(lt[:, 5]))
    assert gaps[np.isfinite(gaps)].min() == pytest.approx(0.36, abs=0.011)


def contact_delays(log, t_from=3.0, min_swing=0.015):
    """(touchdown -> LOADED, lift-off -> not touching) delays, s, over steady swings higher
    than min_swing. Truth from the foot tip height above the ground."""
    t = np.array([o.t for o, _ in log])
    C = np.array([o.contact for o, _ in log])
    G = np.array([tr["gap"] for _, tr in log])
    down, up = [], []
    for leg in range(6):
        on = G[:, leg] < 0.001
        edges = np.flatnonzero(on[1:] != on[:-1]) + 1
        for a, b in zip(edges[:-1], edges[1:]):                 # [a, b) one phase
            if t[a] < t_from or on[a] or G[a:b, leg].max() < min_swing:
                continue                                         # want swings: lift at a, land at b
            j = next((j for j in range(a, b) if C[j, leg] not in (Contact.TOUCH, Contact.LOADED)), None)
            up.append(t[j] - t[a] if j is not None else np.inf)
            j = next((j for j in range(b, len(t)) if C[j, leg] == Contact.LOADED), None)
            if j is not None:
                down.append(t[j] - t[b])
    return np.array(down), np.array(up)


def test_contact_delays_walking(walk):
    down, up = contact_delays(walk[1])
    assert len(down) > 15 and len(up) > 15
    # touchdown: one 80 ms pressure conversion + two 20 ms polls at worst, plus jitter
    assert np.median(down) <= 0.08 and down.max() <= 0.2
    # lift-off: needs the foot above the near height before RELEASE counts
    # (slow bands, 3 s cycles, rise past the near height later: up to ~0.27 s)
    assert np.isfinite(up).all() and np.median(up) <= 0.15 and up.max() <= 0.3


def test_contacts_on_stairs():
    """Feet landing on 25 mm steps read like feet on the floor (proximity looks straight down)."""
    _, log = run(vx=0.08, seconds=14.0, world="stairs")
    down, up = contact_delays(log)
    assert len(down) > 30
    assert np.median(down) <= 0.08 and np.isfinite(up).all()
