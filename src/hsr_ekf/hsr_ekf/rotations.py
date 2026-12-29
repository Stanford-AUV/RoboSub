"""Matrix helpers for rotations."""
import numpy as np


def skew(v):
    """[v]x, so that skew(v) @ b == cross(v, b)."""
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def is_rotation(R, tol=1e-9):
    """True if R is a 3x3 rotation matrix (orthogonal, det +1) within tol."""
    R = np.asarray(R, dtype=float)
    if R.shape != (3, 3) or not np.all(np.isfinite(R)):
        return False
    return bool(np.all(np.abs(R.T @ R - np.eye(3)) <= tol) and abs(np.linalg.det(R) - 1.0) <= tol)
