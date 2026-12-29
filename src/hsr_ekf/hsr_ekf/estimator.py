"""Runs the filter on time-stamped readings: ordering, gaps, thrust, and rejected sensors."""
from math import ceil

import numpy as np

from .ekf import ErrorStateEKF

MAX_STEP = 0.02      # s, longest single prediction step
MAX_LATE = 0.1       # s, readings older than this are dropped
MAX_JUMP = 1.0       # s, a larger clock jump restarts the velocities
THRUST_TIMEOUT = 0.5  # s, after this arduino.py has driven the thrusters to neutral
MAX_REJECTED = 20    # readings in a row the gate may reject before one is let through


class Estimator:
    def __init__(self, process, sensors, thruster_map, thrust_limits, initial_std):
        """
        sensors:        name -> Measurement
        thruster_map:   6x8, newtons and N m from thrusts in kgf (dynamics.load_thrusters)
        thrust_limits:  (lowest, highest) thrust the hardware delivers, kgf
        initial_std:    12 standard deviations of the first estimate
        """
        self.process = process
        self.sensors = sensors
        self.thruster_map = thruster_map
        self.thrust_limits = thrust_limits
        self.P0 = np.diag(np.square(initial_std))
        self.time = None
        self.ekf = None
        self.rejected = dict.fromkeys(sensors, 0)
        self.nis = {}  # last NIS of each sensor; averages to its dimension if tuned right
        self._tau = np.zeros(6)
        self._thrust_time = -np.inf

    def reset(self, t, position, quaternion, pose_cov=None):
        """Restart at a pose, at rest."""
        P = self.P0.copy()
        if pose_cov is not None:
            P[:6, :6] = pose_cov
        self.ekf = ErrorStateEKF(self.process, np.concatenate([position, quaternion, np.zeros(6)]), P)
        self.time = t

    def set_thrusts(self, t, thrusts):
        """Thrusts in force from time t on, kgf, one per thruster."""
        if not np.all(np.isfinite(thrusts)):
            return
        if self.ekf is not None:
            self.predict_to(t)
        self._tau = self.thruster_map @ np.clip(thrusts, *self.thrust_limits)
        self._thrust_time = t

    def tau(self, t):
        """The wrench acting at time t."""
        return self._tau if t - self._thrust_time <= THRUST_TIMEOUT else np.zeros(6)

    def acceleration(self):
        """Body acceleration [v_dot, w_dot] the process model expects now."""
        return self.process.acceleration(self.ekf.x, self.tau(self.time))

    def predict_to(self, t):
        """Advance the estimate to time t. Returns False if t is too old to use."""
        gap = t - self.time
        if abs(gap) > MAX_JUMP:
            self.reset(t, self.ekf.x[:3], self.ekf.x[3:7], self.ekf.P[:6, :6])
            return True
        if gap <= 0:
            return gap >= -MAX_LATE
        tau = self.tau(t)
        steps = ceil(gap / MAX_STEP)
        for _ in range(steps):
            self.ekf.predict(tau, gap / steps)
        self.time = t
        return True

    def measure(self, name, t, z, variance):
        """Use one reading and its variance per axis. Returns True if it changed the estimate.

        A slightly late reading is applied to the current estimate.
        """
        if self.ekf is None or not np.all(np.isfinite(np.append(z, variance))) or not self.predict_to(t):
            return False
        accepted, self.nis[name] = self.ekf.update(
            self.sensors[name], z, variance, gated=self.rejected[name] < MAX_REJECTED)
        self.rejected[name] = 0 if accepted else self.rejected[name] + 1
        return accepted
