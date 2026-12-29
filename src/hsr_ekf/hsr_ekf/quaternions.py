"""Quaternion algebra, scalar-last [x, y, z, w], Hamilton product, body to world.

q and -q are the same rotation. Scalar arithmetic is used throughout because it is
several times faster than NumPy calls on arrays this small.
"""
from math import atan2, cos, sin, sqrt

import numpy as np

SMALL_ANGLE = 1e-10  # below this, Exp and Log use their Taylor forms


def quat_identity():
    return np.array([0.0, 0.0, 0.0, 1.0])


def quat_normalize(q):
    """q / |q|, sign kept. Raises ValueError for a zero quaternion."""
    x, y, z, w = q
    n = sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        raise ValueError("zero quaternion")
    return np.array([x / n, y / n, z / n, w / n])


def quat_conjugate(q):
    """Inverse rotation of a unit quaternion."""
    x, y, z, w = q
    return np.array([-x, -y, -z, w], dtype=float)


def quat_multiply(p, q):
    """Hamilton product; R(p * q) = R(p) R(q)."""
    px, py, pz, pw = p
    qx, qy, qz, qw = q
    return np.array([
        pw * qx + px * qw + py * qz - pz * qy,
        pw * qy - px * qz + py * qw + pz * qx,
        pw * qz + px * qy - py * qx + pz * qw,
        pw * qw - px * qx - py * qy - pz * qz,
    ], dtype=float)


def quat_to_R(q):
    """Rotation matrix with v_world = R v_body. q is normalized here."""
    x, y, z, w = quat_normalize(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def R_to_quat(R):
    """Unit quaternion (w >= 0) of a rotation matrix, by Shepperd's method.

    Dividing by the largest component keeps it accurate near half turns.
    """
    R = np.asarray(R, dtype=float)
    t = np.trace(R)
    four_sq = np.array([1 + 2 * R[0, 0] - t, 1 + 2 * R[1, 1] - t, 1 + 2 * R[2, 2] - t, 1 + t])
    i = int(np.argmax(four_sq))
    if i == 3:
        q = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], four_sq[3]])
    else:
        j, k = (i + 1) % 3, (i + 2) % 3
        q = np.empty(4)
        q[i] = four_sq[i]
        q[j] = R[i, j] + R[j, i]
        q[k] = R[i, k] + R[k, i]
        q[3] = R[k, j] - R[j, k]
    return quat_normalize(-q if q[3] < 0 else q)


def quat_exp(rotvec):
    """Unit quaternion of a rotation vector (axis times angle, rad)."""
    x, y, z = rotvec
    theta = sqrt(x * x + y * y + z * z)
    s = 0.5 if theta < SMALL_ANGLE else sin(0.5 * theta) / theta
    return np.array([s * x, s * y, s * z, cos(0.5 * theta)])


def quat_log(q):
    """Rotation vector of q, angle in [0, pi]. Inverse of quat_exp."""
    x, y, z, w = quat_normalize(q)
    if w < 0:
        x, y, z, w = -x, -y, -z, -w
    n = sqrt(x * x + y * y + z * z)
    s = 2.0 / w if n < SMALL_ANGLE else 2.0 * atan2(n, w) / n
    return np.array([s * x, s * y, s * z])


def quat_rotate(q, v):
    """R(q) v."""
    return quat_to_R(q) @ v


def quat_error(q_ref, q):
    """Body-frame rotation vector d with q = q_ref * Exp(d)."""
    return quat_log(quat_multiply(quat_conjugate(q_ref), q))
