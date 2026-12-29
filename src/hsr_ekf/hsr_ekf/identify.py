"""Fit the hydrodynamic coefficients to recorded motion by least squares.

The equation of motion is linear in 22 unknowns: added mass (6), linear drag (6),
quadratic drag (6), net weight (1) and righting lever (3). Mass, inertia and r_g are taken
as known. Integrating it over short windows means the noisy velocity is never differentiated:

    integral(tau) = M (nu1 - nu0) + integral(S(nu) M nu + D(nu) nu + g(q))
"""
from dataclasses import dataclass

import numpy as np

from .dynamics import coriolis_operator, rigid_body_mass, world_up
from .rotations import skew

NAMES = tuple(f"{group}.{axis}" for group in ("added_mass", "linear_drag", "quadratic_drag")
              for axis in ("surge", "sway", "heave", "roll", "pitch", "yaw")) + (
              "net_weight", "righting.x", "righting.y", "righting.z")


@dataclass
class Fit:
    values: np.ndarray    # in the order of NAMES, same signs and units as vehicle_model.yaml
    std: np.ndarray       # standard error of each value
    condition: float      # of the scaled problem; large means the motion cannot tell values apart
    residual: np.ndarray  # rms misfit per axis, N and N m


def fit(params, t, q, nu, tau, window=0.5):
    """Fit from samples at times t (n,): q (n,4), nu (n,6), and tau (n,6) held from each t on."""
    M = rigid_body_mass(params)
    n = len(t)
    A, b = np.zeros((n, 6, 22)), np.zeros((n, 6))
    for i in range(n):
        S, up = coriolis_operator(nu[i]), world_up(q[i])
        A[i, :, :6] = -S * nu[i]                      # added mass inside the Coriolis term
        A[i, :, 6:12] = np.diag(-nu[i])
        A[i, :, 12:18] = np.diag(-np.abs(nu[i]) * nu[i])
        A[i, :3, 18] = up
        A[i, 3:, 19:] = -skew(up)
        b[i] = -S @ M @ nu[i]

    step = max(1, round(window / np.median(np.diff(t))))
    edges = np.arange(0, n, step)
    dt = np.diff(t)[:, None]
    # tau is held between samples; the rest varies smoothly.
    b = _over_windows(dt * (tau[:-1] + 0.5 * (b[1:] + b[:-1])), edges) - np.diff(nu[edges], axis=0) @ M.T
    A = _over_windows(0.5 * dt[:, None] * (A[1:] + A[:-1]), edges)
    A[:, range(6), range(6)] -= np.diff(nu[edges], axis=0)

    # Two passes: the first finds how noisy each axis is, the second weights by it.
    weight = np.ones(6)
    for _ in range(2):
        Aw, bw = (A * weight[:, None]).reshape(-1, 22), (b * weight).reshape(-1)
        scale = np.linalg.norm(Aw, axis=0)
        if np.any(scale == 0):
            raise ValueError("no motion on: " + ", ".join(np.array(NAMES)[scale == 0]))
        values = np.linalg.lstsq(Aw / scale, bw, rcond=None)[0] / scale
        misfit = np.sqrt(np.mean((b - A @ values) ** 2, axis=0))
        weight = 1 / np.maximum(misfit, 1e-9)
    # misfit weights make the scaled residual unit variance, so the covariance is (A^T A)^-1.
    scaled = (A * weight[:, None]).reshape(-1, 22) / scale
    std = np.sqrt(np.diag(np.linalg.inv(scaled.T @ scaled))) / scale
    return Fit(values, std, float(np.linalg.cond(Aw / scale)), misfit / window)


def _over_windows(steps, edges):
    """Sum of steps between consecutive edges."""
    total = np.concatenate([np.zeros((1,) + steps.shape[1:]), np.cumsum(steps, axis=0)])
    return np.diff(total[edges], axis=0)
