"""Foot contact states as the firmware publishes them (sensors::ContactState, same values).

Robot-side vocabulary: controllers and the step executor use these; sim/sensors.py produces
them from simulated finger-sensor readings.
"""
from __future__ import annotations

from enum import IntEnum

import numpy as np


class Contact(IntEnum):
    AIR = 0
    NEAR = 1
    TOUCH = 2
    LOADED = 3
    RELEASE = 4
    STALE = 5
    FAULT = 6


def touching(states: np.ndarray) -> np.ndarray:
    s = np.asarray(states)
    return (s == Contact.TOUCH) | (s == Contact.LOADED)


def clear(states: np.ndarray) -> np.ndarray:
    """The sensor positively says the foot is off the ground (not merely unknown)."""
    s = np.asarray(states)
    return (s == Contact.AIR) | (s == Contact.NEAR) | (s == Contact.RELEASE)
