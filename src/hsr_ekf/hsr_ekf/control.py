"""Control laws that use the vehicle model. Not connected to the vehicle.

Desired motion is in the WORLD frame, as path_generator publishes it: position p_d,
velocity v_d, acceleration a_d, attitude q_d, rate w_d, angular acceleration alpha_d.
The state x and the returned wrench tau are in the BODY frame (N, N m; divide by
dynamics.GRAVITY for /wrench, which is in kgf).
"""
import numpy as np

from .quaternions import quat_error, quat_to_R
from .state import P, Q, V, W


def pd_gains(natural_frequency, damping_ratio):
    """Kp, Kd that make the error follow e'' + 2 z wn e' + wn^2 e = 0."""
    wn = np.asarray(natural_frequency, dtype=float)
    return wn ** 2, 2 * np.asarray(damping_ratio) * wn


def feedforward(dynamics, q, w, v_d, a_d, w_d, alpha_d):
    """Tier 1: the wrench the desired motion needs, to be added to the PID output.

    Uses the current attitude q (and rate w) only to express the reference in the body frame.
    """
    R = quat_to_R(q)
    v_ref, w_ref = R.T @ v_d, R.T @ w_d
    # A world-frame vector seen from a turning body also changes because the body turns.
    nu_dot = np.concatenate([R.T @ a_d - np.cross(w, v_ref), R.T @ alpha_d - np.cross(w, w_ref)])
    return dynamics.wrench(q, np.concatenate([v_ref, w_ref]), nu_dot)


def inverse_dynamics(dynamics, x, p_d, q_d, v_d, w_d, a_d, alpha_d, position_gains, attitude_gains):
    """Tier 2: choose the acceleration that removes the error, then solve for its wrench.

    position_gains act on the world-frame error, attitude_gains on the body-frame error.
    """
    R, v, w = quat_to_R(x[Q]), x[V], x[W]
    (kp, kd), (kp_att, kd_att) = position_gains, attitude_gains
    a = a_d + kd * (v_d - R @ v) + kp * (p_d - x[P])
    w_ref = R.T @ w_d
    alpha = (R.T @ alpha_d - np.cross(w, w_ref) + kd_att * (w_ref - w) + kp_att * quat_error(x[Q], q_d))
    return dynamics.wrench(x[Q], x[7:13], np.concatenate([R.T @ a - np.cross(w, v), alpha]))
