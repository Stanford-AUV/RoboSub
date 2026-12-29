"""Matrix helpers for rotations."""
import numpy as np


def skew(v):
    """[v]x, so that skew(v) @ b == cross(v, b)."""
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
