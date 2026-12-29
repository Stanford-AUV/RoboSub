import numpy as np

from ..rotations import skew
from ..state import DV, DW, V, W
from .base import Measurement


class Dvl(Measurement):
    """Velocity of the DVL, which sits at ``offset``: z = v + w x r. Body frame, m/s."""

    def __init__(self, variance, offset):
        self.R = np.diag(np.broadcast_to(variance, 3).astype(float))
        self.offset = np.asarray(offset, dtype=float)
        self.H = np.zeros((3, 12))
        self.H[:, DV] = np.eye(3)
        self.H[:, DW] = -skew(self.offset)

    def linearize(self, x, z):
        return z - x[V] - self.H[:, DW] @ x[W], self.H, self.R
