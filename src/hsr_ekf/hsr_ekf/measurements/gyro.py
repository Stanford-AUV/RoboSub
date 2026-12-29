import numpy as np

from ..state import DW, W
from .base import Measurement


class Gyro(Measurement):
    """Body rates, rad/s. Bias is not estimated."""

    def __init__(self):
        self.H = np.zeros((3, 12))
        self.H[:, DW] = np.eye(3)

    def linearize(self, x, z, variance):
        return z - x[W], self.H, np.diag(variance)
