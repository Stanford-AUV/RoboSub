"""Process models: how the state moves between measurements.

The filter uses three methods, so models are interchangeable:
  step(x, tau, dt)            the state after dt
  error_jacobian(x, tau, dt)  Phi, the 12x12 map of an error across the step
  noise(dt)                   Q, the covariance the step adds
"""
import numpy as np

from .dynamics import Dynamics
from .quaternions import quat_multiply, quat_normalize, quat_to_R
from .rotations import skew
from .state import DP, DTH, DV, DW, NU, P, Q, V, W


def rk4_step(f, x, u, dt):
    """One fourth-order Runge-Kutta step of x_dot = f(x, u), u held constant."""
    k1 = f(x, u)
    k2 = f(x + 0.5 * dt * k1, u)
    k3 = f(x + 0.5 * dt * k2, u)
    k4 = f(x + dt * k3, u)
    return x + (dt / 6.0) * (k1 + 2 * (k2 + k3) + k4)


class ConstantVelocityModel:
    """Body velocity stays constant; all acceleration is noise. Ignores tau."""

    def __init__(self, accel_noise, ang_accel_noise, attitude_noise=0.0):
        """White-noise densities on v_dot (m^2/s^3), w_dot (rad^2/s^3) and attitude (rad^2/s)."""
        self._density = np.zeros(12)
        self._density[DTH] = attitude_noise
        self._density[DV] = accel_noise
        self._density[DW] = ang_accel_noise
        if np.any(self._density < 0):
            raise ValueError("noise densities must be >= 0")

    def acceleration(self, x, tau):
        return np.zeros(6)

    def _derivative(self, x, tau):
        # RK4 stages pass a slightly non-unit quaternion.
        x = x.copy()
        x[Q] = quat_normalize(x[Q])
        dx = np.empty(13)
        dx[P] = quat_to_R(x[Q]) @ x[V]
        dx[Q] = 0.5 * quat_multiply(x[Q], (x[10], x[11], x[12], 0.0))
        dx[NU] = self.acceleration(x, tau)
        return dx

    def step(self, x, tau, dt):
        x = rk4_step(self._derivative, x, tau, dt)
        x[Q] = quat_normalize(x[Q])
        return x

    def error_jacobian(self, x, tau, dt):
        R = quat_to_R(x[Q])
        F = np.zeros((12, 12))
        F[DP, DTH] = -R @ skew(x[V])
        F[DP, DV] = R
        F[DTH, DTH] = -skew(x[W])
        F[DTH, DW] = np.eye(3)
        self._fill_acceleration(F, x)
        return np.eye(12) + F * dt

    def _fill_acceleration(self, F, x):
        pass

    def noise(self, dt):
        return np.diag(self._density * dt)


class HydroModel(ConstantVelocityModel):
    """Acceleration from the equation of motion; noise covers what it leaves out."""

    def __init__(self, params, *noise):
        super().__init__(*noise)
        self.dynamics = Dynamics(params)

    def acceleration(self, x, tau):
        return self.dynamics.acceleration(x[Q], x[NU], tau)

    def _fill_acceleration(self, F, x):
        F[6:12, DTH], F[6:12, 6:12] = self.dynamics.jacobians(x[Q], x[NU])
