"""Runs the filter on time-stamped readings: ordering, gaps, thrust, and rejected sensors."""
from math import ceil

import numpy as np

from .ekf import ErrorStateEKF

MAX_STEP = 0.02     # s, longest single prediction step
MAX_LATE = 0.1      # s, readings older than this are dropped
MAX_JUMP = 1.0      # s, a larger step in the stamps is a bad stamp or a clock change
JUMPS_TO_RESET = 5  # stamps in a row beyond MAX_JUMP that prove the clock changed
MAX_REJECTING = 0.5  # s a sensor may be rejected before its readings are used anyway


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
        self.tau = np.zeros(6)
        self.nis = {}  # last NIS of each sensor; averages to its dimension if tuned right
        self._jumps = 0
        self._rejecting_since = {}

    def reset(self, t, position, quaternion, pose_cov=None):
        """Restart at a pose, at rest."""
        P = self.P0.copy()
        if pose_cov is not None:
            P[:6, :6] = pose_cov
        self.ekf = ErrorStateEKF(self.process, np.concatenate([position, quaternion, np.zeros(6)]), P)
        self.time = t

    def set_thrusts(self, t, thrusts):
        """Thrusts in force from time t on, kgf. They hold until the next call, as the motors do."""
        if np.shape(thrusts) != (self.thruster_map.shape[1],) or not np.all(np.isfinite(thrusts)):
            return False
        if self.ekf is not None and not self.predict_to(t):
            return False
        self.tau = self.thruster_map @ np.clip(thrusts, *self.thrust_limits)
        return True

    def acceleration(self):
        """Body acceleration [v_dot, w_dot] the process model expects now."""
        return self.process.acceleration(self.ekf.x, self.tau)

    def predict_to(self, t):
        """Advance the estimate to time t. Returns False if t cannot be used."""
        gap = t - self.time
        if abs(gap) > MAX_JUMP:
            self._jumps += 1
            if self._jumps < JUMPS_TO_RESET:
                return False
            self.reset(t, self.ekf.x[:3], self.ekf.x[3:7], self.ekf.P[:6, :6])
            gap = 0.0
        self._jumps = 0
        if gap <= 0:
            return gap >= -MAX_LATE
        steps = ceil(gap / MAX_STEP)
        for _ in range(steps):
            self.ekf.predict(self.tau, gap / steps)
        self.time = t
        return True

    def measure(self, name, t, z, variance):
        """Use one reading and its variance per axis. Returns True if it changed the estimate.

        A slightly late reading is compared with the estimate stepped back to its time, and the
        correction is applied to the current estimate.
        """
        if self.ekf is None or not np.all(np.isfinite(np.append(z, variance))) or not self.predict_to(t):
            return False
        sensor = self.sensors[name]
        since = self._rejecting_since.get(name, t)
        late = self.time - t
        then = self.process.step(self.ekf.x, self.tau, -late) if late > 0 else None
        accepted, self.nis[name] = self.ekf.update(sensor, z, variance, t - since <= MAX_REJECTING, then)
        if self.nis[name] <= sensor.gate:
            self._rejecting_since.pop(name, None)
        else:
            self._rejecting_since[name] = since
        return accepted
