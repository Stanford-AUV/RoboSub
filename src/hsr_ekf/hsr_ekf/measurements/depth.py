import numpy as np

from ..quaternions import quat_to_R
from ..rotations import skew
from ..state import DP, DTH, P, Q
from .base import Measurement


class Depth(Measurement):
    """Height of the pressure port in the world: z = [p + R r]_z. Reading: metres, z up."""

    def __init__(self, variance, offset=(0.0, 0.0, 0.0)):
        self.R = np.array([[float(variance)]])
        self.offset = np.asarray(offset, dtype=float)
        self._skew = skew(self.offset)

    def linearize(self, x, z):
        up_row = quat_to_R(x[Q])[2]
        H = np.zeros((1, 12))
        H[0, DP] = 0.0, 0.0, 1.0
        H[0, DTH] = -up_row @ self._skew
        return np.array([z - x[P][2] - up_row @ self.offset]), H, self.R
