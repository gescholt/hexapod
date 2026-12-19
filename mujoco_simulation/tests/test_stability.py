import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from hexapod.stability import margin  # noqa: E402

SQUARE = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], dtype=float)


def test_inside_square():
    assert np.isclose(margin(SQUARE, np.array([0.5, 0.5])), 0.5)
    assert np.isclose(margin(SQUARE, np.array([0.2, 0.5])), 0.2)


def test_outside_is_negative():
    assert np.isclose(margin(SQUARE, np.array([1.3, 0.5])), -0.3)


def test_order_and_interior_points_do_not_matter():
    pts = np.vstack([SQUARE[[2, 0, 3, 1]], [[0.5, 0.5]]])
    assert np.isclose(margin(pts, np.array([0.5, 0.5])), 0.5)


def test_fewer_than_three_feet():
    assert margin(SQUARE[:2], np.array([0.5, 0.0])) == -np.inf
