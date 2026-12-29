"""Tests for hsr_ekf.rotations.

Run from src/hsr_ekf:
    python3 -m pytest test/test_rotations.py -q
"""
import numpy as np
from scipy.spatial.transform import Rotation

from hsr_ekf.rotations import skew

SEED = 106


def test_skew_matches_cross_product():
    rng = np.random.default_rng(SEED)
    for _ in range(20):
        a = rng.normal(size=3)
        b = rng.normal(size=3)
        assert np.allclose(skew(a) @ b, np.cross(a, b), atol=1e-12)


def test_skew_is_skew_symmetric():
    S = skew(np.array([1.0, -2.0, 3.0]))
    assert S.shape == (3, 3)
    assert np.allclose(S.T, -S)
    assert np.allclose(np.diag(S), 0.0)


def test_skew_accepts_a_list():
    assert np.allclose(skew([0.0, 0.0, 1.0]) @ np.array([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0])


def test_skew_of_a_vector_times_itself_is_zero():
    v = np.array([0.3, -1.2, 2.0])
    assert np.allclose(skew(v) @ v, 0.0, atol=1e-12)


def test_skew_of_integer_input_is_float():
    S = skew(np.array([1, 2, 3]))
    assert S.dtype == np.float64
    S *= 0.5
    assert np.allclose(S @ [1.0, 0.0, 0.0], 0.5 * np.cross([1, 2, 3], [1, 0, 0]))
