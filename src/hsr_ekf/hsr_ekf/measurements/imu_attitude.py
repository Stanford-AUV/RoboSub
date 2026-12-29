import numpy as np

from ..quaternions import quat_error, quat_to_R
from ..state import DTH, Q
from .base import Measurement


class ImuAttitude(Measurement):
    """Attitude quaternion from the IMU, compared as a body-frame rotation vector.

    ``variance`` is about the world axes [x, y, z], because that is where the IMU's error
    lives: tilt is held by gravity, heading by nothing. It is turned into the body frame.
    """

    def __init__(self, variance):
        self.variance = np.broadcast_to(variance, 3).astype(float)
        self.H = np.zeros((3, 12))
        self.H[:, DTH] = np.eye(3)

    def linearize(self, x, z):
        R = quat_to_R(x[Q])
        return quat_error(x[Q], z), self.H, (R.T * self.variance) @ R
