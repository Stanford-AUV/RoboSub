"""State layout and the operators that connect the state and the error state."""
import numpy as np

from .quaternions import quat_error, quat_exp, quat_multiply, quat_normalize

P, Q, V, W = slice(0, 3), slice(3, 7), slice(7, 10), slice(10, 13)  # state x
NU = slice(7, 13)
DP, DTH, DV, DW = slice(0, 3), slice(3, 6), slice(6, 9), slice(9, 12)  # error state dx


def state_plus(x, dx):
    """x (+) dx: add the error, composing the attitude on the body side."""
    out = np.empty(13)
    out[P] = x[P] + dx[DP]
    out[Q] = quat_normalize(quat_multiply(x[Q], quat_exp(dx[DTH])))
    out[NU] = x[NU] + dx[6:12]
    return out


def state_minus(x1, x0):
    """x1 (-) x0: the dx with x1 = x0 (+) dx."""
    return np.concatenate([x1[P] - x0[P], quat_error(x0[Q], x1[Q]), x1[NU] - x0[NU]])
