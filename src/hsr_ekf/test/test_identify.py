import numpy as np
import pytest
from helpers import make_state

from hsr_ekf.identify import NAMES, fit
from hsr_ekf.process import HydroModel


def record(params, seconds=60, dt=0.01, still=()):
    """A run that excites every axis, sampled without noise."""
    model, x = HydroModel(params, 0, 0), make_state()
    amplitude = np.array([35.0, 35, 30, 1.5, 2.5, 2.0])
    amplitude[list(still)] = 0
    rate = np.array([0.7, 0.9, 1.1, 1.3, 1.0, 0.6])
    t = dt * np.arange(int(seconds / dt))
    xs, taus = [], []
    for time in t:
        s = np.sin(rate * time) + 0.6 * np.sin(2.7 * rate * time + 1)
        tau = amplitude * s + np.array([0, 0, params.net_weight, 0, 0, 0])
        xs.append(x), taus.append(tau)
        x = model.step(x, tau, dt)
    xs = np.array(xs)
    return t, xs[:, 3:7], xs[:, 7:], np.array(taus)


def expected(p):
    return np.concatenate([p.added_mass, p.linear_drag, p.quadratic_drag, [p.net_weight], p.righting])


def test_recovers_known_coefficients_from_clean_data(awkward_params):
    t, q, nu, tau = record(awkward_params)
    result = fit(awkward_params, [(t, q, nu, tau)])
    assert len(NAMES) == 22
    assert np.allclose(result.values, expected(awkward_params), rtol=5e-3, atol=0.01)


def test_standard_errors_cover_the_error_with_noise(awkward_params, rng):
    t, q, nu, tau = record(awkward_params)
    nu = nu + rng.normal(size=nu.shape) * np.repeat([0.005, 0.001], 3)
    result = fit(awkward_params, [(t, q, nu, tau)])
    z = (result.values - expected(awkward_params)) / result.std
    assert np.sqrt(np.mean(z ** 2)) < 2.0


def test_separate_segments_fit_as_well_as_one_run(awkward_params):
    t, q, nu, tau = record(awkward_params)
    half = len(t) // 2
    segments = [(t[:half], q[:half], nu[:half], tau[:half]), (t[half:], q[half:], nu[half:], tau[half:])]
    assert np.allclose(fit(awkward_params, segments).values, expected(awkward_params), rtol=5e-3, atol=0.01)


def test_standard_errors_stay_honest_with_a_slow_dvl(awkward_params, rng):
    """8 Hz velocity, interpolated: neighbouring samples share their error."""
    t, q, nu, tau = record(awkward_params)
    dvl = nu[::12, :3] + rng.normal(size=nu[::12, :3].shape) * 0.02
    nu = nu.copy()
    nu[:, :3] = np.column_stack([np.interp(t, t[::12], dvl[:, i]) for i in range(3)])
    result = fit(awkward_params, [(t, q, nu, tau)], window=1.0)
    z = (result.values - expected(awkward_params)) / result.std
    assert np.sqrt(np.mean(z ** 2)) < 2.5


def test_reports_when_the_motion_says_nothing(params):
    """At rest nothing but the buoyancy is visible, and the fit must say so."""
    n = 1000
    q, nu = np.tile([0.0, 0, 0, 1], (n, 1)), np.zeros((n, 6))
    with pytest.raises(ValueError, match="no motion on"):
        fit(params, [(0.01 * np.arange(n), q, nu, nu)])
