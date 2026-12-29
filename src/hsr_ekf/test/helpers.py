import numpy as np

from hsr_ekf.quaternions import quat_exp
from hsr_ekf.state import state_minus, state_plus


def make_state(p=(0, 0, 0), rotvec=(0, 0, 0), v=(0, 0, 0), w=(0, 0, 0)):
    return np.concatenate([p, quat_exp(rotvec), v, w]).astype(float)


def random_state(rng, speed=1.0, rate=1.0):
    q = rng.normal(size=4)
    return np.concatenate([rng.normal(size=3), q / np.linalg.norm(q),
                           speed * rng.normal(size=3), rate * rng.normal(size=3)])


def jacobian(f, x, h=1e-6):
    """Central difference of f at x."""
    return np.column_stack([(f(x + h * e) - f(x - h * e)) / (2 * h) for e in np.eye(len(x))])


def error_jacobian(step, x):
    """Central difference of step through the error state: the numerical Phi."""
    nominal = step(x)
    return jacobian(lambda dx: state_minus(step(state_plus(x, dx)), nominal), np.zeros(12))
