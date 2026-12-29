import numpy as np
from helpers import make_state, random_state

from hsr_ekf.state import state_minus, state_plus


def test_plus_and_minus_are_inverses():
    rng = np.random.default_rng(0)
    for _ in range(50):
        x, dx = random_state(rng), 0.5 * rng.normal(size=12)
        assert np.allclose(state_minus(state_plus(x, dx), x), dx, atol=1e-12)


def test_attitude_error_is_applied_in_the_body_frame():
    x = make_state(rotvec=[0, 0, np.pi / 2])  # facing left
    dx = np.zeros(12)
    dx[4] = 0.1  # pitch about the vehicle's own y axis
    expected = make_state(rotvec=[0, 0, np.pi / 2])
    c, s = np.cos(0.05), np.sin(0.05)
    r = np.sqrt(0.5)
    expected[3:7] = [-r * s, r * s, r * c, r * c]
    assert np.allclose(state_plus(x, dx), expected, atol=1e-12)


def test_inputs_are_not_modified():
    x, dx = make_state(p=[1, 2, 3]), np.ones(12)
    state_plus(x, dx)
    assert np.array_equal(x, make_state(p=[1, 2, 3])) and np.array_equal(dx, np.ones(12))
