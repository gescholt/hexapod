"""Contact threshold suggestions from an air and a standing session (no robot)."""

from __future__ import annotations

import struct

import numpy as np
from hexapod_protocol import telemetry as tlm

from data import SessionLogger, SessionReplay
from data.contact_calibration import (
    NUM_FEET,
    raw_feet,
    render_thresholds,
    suggest_thresholds,
)

from .replay_fixtures import _frame

BASELINE = 4_000_000
AIR_PROX, FLOOR_PROX = 300, 2600
LOADED = 2400  # counts added by standing
NOISE = 15


def _session(tmp_path, name, prox, pres) -> SessionReplay:
    logger = SessionLogger(out_dir=tmp_path / name, robot_name=name, firmware={})
    for k in range(len(prox)):
        payload = b"".join(
            struct.pack("<Hi", int(prox[k, f]), int(pres[k, f]))
            for f in range(NUM_FEET)
        )
        logger.log_raw_frame(
            _frame(int(tlm.StreamId.I2C_SENSORS_RAW), payload, 1000 + 10 * k)
        )
    logger.close()
    return SessionReplay(logger.dir)


def _readings(n=300, seed=0, dead_foot=None, blind_foot=None):
    rng = np.random.default_rng(seed)
    air_prox = AIR_PROX + rng.normal(0, 10, (n, NUM_FEET))
    air_pres = BASELINE + rng.normal(0, NOISE, (n, NUM_FEET))
    st_prox = FLOOR_PROX + rng.normal(0, 30, (n, NUM_FEET))
    st_pres = BASELINE + LOADED + rng.normal(0, NOISE, (n, NUM_FEET))
    if dead_foot is not None:  # pressure sensor that does not see the load
        st_pres[:, dead_foot] = air_pres[:, dead_foot]
    if blind_foot is not None:  # proximity window covered
        st_prox[:, blind_foot] = air_prox[:, blind_foot]
    return air_prox, air_pres, st_prox, st_pres


def test_suggestions_sit_between_air_and_floor():
    rows = suggest_thresholds(*_readings())
    assert all(r.ok for r in rows)
    for r in rows:
        assert AIR_PROX < r.near < FLOOR_PROX
        assert 6 * NOISE <= r.touch < r.load < LOADED
        assert abs(r.touch - 0.3 * LOADED) < 30 and abs(r.load - 0.6 * LOADED) < 30
        assert abs(r.baseline - BASELINE) < 5


def test_noise_floor_raises_touch_on_a_light_foot():
    air_prox, air_pres, st_prox, st_pres = _readings()
    st_pres[:, 2] = BASELINE + 300  # lightly loaded foot: 0.3 x 300 < 6 x noise
    r = suggest_thresholds(air_prox, air_pres, st_prox, st_pres)[2]
    assert r.ok
    assert r.touch >= 6 * NOISE * 0.8 and r.load < 300


def test_feet_that_do_not_separate_get_no_suggestion():
    rows = suggest_thresholds(*_readings(dead_foot=1, blind_foot=4))
    assert not rows[1].ok and "standing adds" in rows[1].problems[0]
    assert rows[1].touch is None
    assert not rows[4].ok and "proximity" in rows[4].problems[0]
    assert all(rows[f].ok for f in (0, 2, 3, 5))
    text = render_thresholds(rows)
    assert "standing adds" in text and text.count(" ok") == 4


def test_from_recorded_sessions(tmp_path):
    air_prox, air_pres, st_prox, st_pres = _readings(n=120)
    air = _session(tmp_path, "air", air_prox, air_pres)
    stand = _session(tmp_path, "stand", st_prox, st_pres)
    ap, ar = raw_feet(air)
    assert ap.shape == (120, NUM_FEET)
    rows = suggest_thresholds(ap, ar, *raw_feet(stand))
    assert all(r.ok for r in rows)


def test_missing_stream_is_reported(tmp_path):
    empty = np.zeros((0, NUM_FEET))
    rows = suggest_thresholds(empty, empty, empty, empty)
    assert all(not r.ok and "fewer than 10" in r.problems[0] for r in rows)
