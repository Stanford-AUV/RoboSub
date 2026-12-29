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


def fit(params, segments, window=0.5, blocks=10):
    """Fit from one or more stretches of motion.

    Each segment is (t, q, nu, tau): times (n,), attitude (n,4), velocity (n,6), and wrench
    (n,6), where each wrench holds until the next time.
    """
    M = rigid_body_mass(params)
    parts = [_windows(M, *segment, window) for segment in segments]
    A, b = (np.concatenate(p) for p in zip(*parts))
    still = np.linalg.norm(A, axis=(0, 1)) == 0
    if np.any(still):
        raise ValueError("no motion on: " + ", ".join(np.array(NAMES)[still]))
    if len(b) < 2 * blocks:
        raise ValueError(f"only {len(b)} windows of data; need at least {2 * blocks}")

    # Two passes: the first finds how noisy each axis is, the second weights by it.
    values, _ = _solve(A, b, np.ones(6))
    misfit = np.sqrt(np.mean((b - A @ values) ** 2, axis=0))
    weight = 1 / np.maximum(misfit, 1e-9)
    values, condition = _solve(A, b, weight)

    # Jackknife: refit without each block of time and see how far the values move. Unlike the
    # textbook formula, this stays honest when neighbouring windows share an error.
    block = np.arange(len(b)) * blocks // len(b)
    refits = np.array([_solve(A[block != k], b[block != k], weight)[0] for k in range(blocks)])
    std = np.sqrt((blocks - 1) * np.var(refits, axis=0))
    return Fit(values, std, condition, misfit / window)


def _windows(M, t, q, nu, tau, window):
    """The equations of one segment, one per window and axis: A @ values = b."""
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

    edges = np.arange(0, n, max(1, round(window / np.median(np.diff(t)))))
    dt = np.diff(t)[:, None]
    # tau is held between samples; the rest varies smoothly.
    b = _sums(dt * (tau[:-1] + 0.5 * (b[1:] + b[:-1])), edges) - np.diff(nu[edges], axis=0) @ M.T
    A = _sums(0.5 * dt[:, None] * (A[1:] + A[:-1]), edges)
    A[:, range(6), range(6)] -= np.diff(nu[edges], axis=0)
    return A, b


def _sums(steps, edges):
    """Sum of steps between consecutive edges."""
    total = np.concatenate([np.zeros((1,) + steps.shape[1:]), np.cumsum(steps, axis=0)])
    return np.diff(total[edges], axis=0)


def _solve(A, b, weight):
    A, b = (A * weight[:, None]).reshape(-1, A.shape[2]), (b * weight).reshape(-1)
    scale = np.linalg.norm(A, axis=0)
    return np.linalg.lstsq(A / scale, b, rcond=None)[0] / scale, float(np.linalg.cond(A / scale))
