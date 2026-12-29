"""Error-state EKF. It knows nothing about specific sensors, vehicle models, or time stamps."""
import numpy as np

from .quaternions import quat_normalize
from .rotations import skew
from .state import DTH, Q, state_plus


class ErrorStateEKF:
    """State x (13) and the covariance P (12x12) of the error state."""

    def __init__(self, process, x0, P0):
        self.process = process
        self.x = np.array(x0, dtype=float)
        self.x[Q] = quat_normalize(self.x[Q])
        self.P = np.array(P0, dtype=float)

    def predict(self, tau, dt):
        """Advance dt seconds under the wrench tau (body frame, N and N m)."""
        Phi = self.process.error_jacobian(self.x, tau, dt)
        self.x = self.process.step(self.x, tau, dt)
        self.P = _symmetric(Phi @ self.P @ Phi.T + self.process.noise(dt))

    def update(self, sensor, z, variance, gated=True, at=None):
        """Correct with reading z and its noise variance per axis.

        ``at`` is the state when z was measured, if that is not now. Returns (accepted, nis);
        a rejected reading changes nothing.
        """
        y, H, R = sensor.linearize(self.x if at is None else at, z, variance)
        HP = H @ self.P
        S = HP @ H.T + R
        nis = float(y @ np.linalg.solve(S, y))
        if gated and not nis <= sensor.gate:  # also catches NaN
            return False, nis

        K = np.linalg.solve(S, HP).T
        dx = K @ y
        self.x = state_plus(self.x, dx)
        # Joseph form: stays positive definite under rounding. Then the reset: the
        # attitude error is now measured from the corrected attitude.
        A = np.eye(12) - K @ H
        P = A @ self.P @ A.T + K @ R @ K.T
        G = np.eye(12)
        G[DTH, DTH] -= 0.5 * skew(dx[DTH])
        self.P = _symmetric(G @ P @ G.T)
        return True, nis


def _symmetric(P):
    return 0.5 * (P + P.T)
