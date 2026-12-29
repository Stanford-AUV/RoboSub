"""Vehicle dynamics in the body frame (Fossen's form, z up):

    M nu_dot + C(nu) nu + D(nu) nu + g(q) = tau

Added mass and drag follow Fossen's sign: the coefficients are negative, so M and D
come out positive.
"""
from dataclasses import dataclass

import numpy as np
import yaml

from .rotations import skew

GRAVITY = 9.80665  # m/s^2; also newtons per kgf


@dataclass(frozen=True)
class VehicleParams:
    """Physical parameters; see config/vehicle_model.yaml for units and sources."""

    mass: float
    displacement: float
    inertia: np.ndarray
    r_g: np.ndarray
    r_b: np.ndarray
    added_mass: np.ndarray
    linear_drag: np.ndarray
    quadratic_drag: np.ndarray

    @property
    def net_weight(self):
        """W - B in newtons. Negative when the vehicle floats."""
        return (self.mass - self.displacement) * GRAVITY

    @property
    def righting(self):
        """W r_g - B r_b in N m: the lever that turns the vehicle upright."""
        return (self.mass * self.r_g - self.displacement * self.r_b) * GRAVITY


def load_params(path):
    """Read VehicleParams from YAML, rejecting wrong shapes and wrong-sign coefficients."""
    with open(path) as f:
        data = yaml.safe_load(f)
    shapes = {"mass": (), "displacement": (), "inertia": (3, 3), "r_g": (3,), "r_b": (3,),
              "added_mass": (6,), "linear_drag": (6,), "quadratic_drag": (6,)}
    values = {}
    for key, shape in shapes.items():
        values[key] = np.array(data[key], dtype=float)
        if values[key].shape != shape or not np.all(np.isfinite(values[key])):
            raise ValueError(f"{key}: expected finite values of shape {shape}")
    if values["mass"] <= 0 or values["displacement"] <= 0:
        raise ValueError("mass and displacement must be positive")
    for key in ("added_mass", "linear_drag", "quadratic_drag"):
        if np.any(values[key] > 0):
            raise ValueError(f"{key}: Fossen coefficients must be <= 0")
    return VehicleParams(**values)


def load_thrusters(path):
    """The 6x8 map from thrusts (kgf) to body wrench (N, N m), and the thrust limits (kgf)."""
    with open(path) as f:
        data = yaml.safe_load(f)
    rows = np.array(data["thrusters"], dtype=float)
    position, direction = rows[:, :3], rows[:, 3:]
    direction = direction / np.linalg.norm(direction, axis=1, keepdims=True)
    return GRAVITY * np.hstack([direction, np.cross(position, direction)]).T, tuple(data["thrust_limits"])


def rigid_body_mass(p):
    """Rigid-body mass matrix about the body origin."""
    M = np.zeros((6, 6))
    M[:3, :3] = p.mass * np.eye(3)
    M[3:, :3] = p.mass * skew(p.r_g)
    M[:3, 3:] = -M[3:, :3]
    M[3:, 3:] = p.inertia
    return M


def world_up(q):
    """World +z seen from the body: R(q)^T e3."""
    x, y, z, w = q
    return np.array([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)])


def coriolis_operator(nu):
    """S(nu) with C(nu) nu = S(nu) M nu, for any symmetric M."""
    S = np.zeros((6, 6))
    S[:3, :3] = S[3:, 3:] = skew(nu[3:])
    S[3:, :3] = skew(nu[:3])
    return S


class Dynamics:
    """The equation of motion for one vehicle, with M inverted once."""

    def __init__(self, params):
        self.params = params
        self.M = rigid_body_mass(params) - np.diag(params.added_mass)
        self.M_inv = np.linalg.inv(self.M)

    def drag(self, nu):
        """D(nu) nu. It has the sign of nu, so on the left side it opposes motion."""
        return -(self.params.linear_drag + self.params.quadratic_drag * np.abs(nu)) * nu

    def restoring(self, q):
        """g(q): weight and buoyancy, moved to the left side."""
        up = world_up(q)
        return np.concatenate([self.params.net_weight * up, skew(self.params.righting) @ up])

    def wrench(self, q, nu, nu_dot):
        """The tau that produces nu_dot: the left side of the equation of motion."""
        return (self.M @ nu_dot + coriolis_operator(nu) @ (self.M @ nu)
                + self.drag(nu) + self.restoring(q))

    def acceleration(self, q, nu, tau):
        """nu_dot from the applied tau."""
        return self.M_inv @ (tau - coriolis_operator(nu) @ (self.M @ nu)
                             - self.drag(nu) - self.restoring(q))

    def jacobians(self, q, nu):
        """d nu_dot / d dtheta (6x3) and d nu_dot / d nu (6x6)."""
        up = skew(world_up(q))
        dg = np.vstack([self.params.net_weight * up, skew(self.params.righting) @ up])

        # d(C nu) = S(nu) M dnu + S(dnu) M nu, and S(dnu) M nu = C(nu) dnu.
        momentum = self.M @ nu
        a, b = skew(momentum[:3]), skew(momentum[3:])
        dc = coriolis_operator(nu) @ self.M
        dc[:3, 3:] -= a
        dc[3:, :3] -= a
        dc[3:, 3:] -= b

        # d(u|u|)/du = 2|u| is continuous, so u = 0 needs no special case.
        dd = -(self.params.linear_drag + 2 * self.params.quadratic_drag * np.abs(nu))
        dc[np.diag_indices(6)] += dd
        return -self.M_inv @ dg, -self.M_inv @ dc
