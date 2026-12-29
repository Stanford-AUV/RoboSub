import numpy as np
import pytest
from helpers import make_state, random_state
from scipy.stats import chi2

from hsr_ekf.ekf import ErrorStateEKF
from hsr_ekf.measurements import Depth, Dvl, Gyro, ImuAttitude
from hsr_ekf.process import ConstantVelocityModel, HydroModel
from hsr_ekf.state import DP, DTH, DV, DW, P, V, W, state_minus, state_plus

ACCEL, ANG_ACCEL = 0.02, 0.02
P0 = np.diag(np.repeat([0.01, 0.01, 0.01, 0.01], 3))


def sensors():
    """name: (sensor, variance, one reading every n steps)"""
    return {"attitude": (ImuAttitude(), np.array([1e-4, 1e-4, 0.01]), 1),
            "gyro": (Gyro(), np.full(3, 1e-3), 1),
            "dvl": (Dvl([-0.125, 0, -0.03]), np.full(3, 1e-3), 10), "depth": (Depth(), 1e-3, 5)}


def read(name, sensor, variance, x, rng):
    """A reading of the true state x with the noise the sensor claims."""
    if name == "attitude":
        R = sensor.linearize(x, x[3:7], variance)[2]
        dx = np.zeros(12)
        dx[DTH] = rng.multivariate_normal(np.zeros(3), R)
        return state_plus(x, dx)[3:7]
    y, _, R = sensor.linearize(x, np.zeros(3) if name != "depth" else 0.0, variance)
    z = -y + rng.multivariate_normal(np.zeros(len(y)), R)
    return z if name != "depth" else z[0]


def simulate(model, steps, rng, dt=0.01):
    """True motion with the model's own noise, filtered. Yields (truth, filter)."""
    x0 = make_state(rotvec=(0.1, -0.1, 0.5))
    truth = state_plus(x0, rng.multivariate_normal(np.zeros(12), P0))
    ekf = ErrorStateEKF(model, x0, P0)
    readings = sensors()
    for i in range(steps):
        tau = np.array([20 * np.sin(0.02 * i), 10, -5.9, 0.2, 0, 0.5 * np.cos(0.01 * i)])
        truth = state_plus(model.step(truth, tau, dt),
                           rng.normal(size=12) * np.sqrt(np.diag(model.noise(dt))))
        ekf.predict(tau, dt)
        for name, (sensor, variance, every) in readings.items():
            if i % every == 0:
                ekf.update(sensor, read(name, sensor, variance, truth, rng), variance, gated=False)
        yield truth, ekf


def test_one_dimensional_update_matches_the_textbook():
    ekf = ErrorStateEKF(ConstantVelocityModel(0, 0), make_state(), np.eye(12))
    accepted, nis = ekf.update(Depth(), 2.0, 1.0)
    assert accepted and np.isclose(nis, 2.0)
    assert np.isclose(ekf.x[P][2], 1.0) and np.isclose(ekf.P[2, 2], 0.5)


def test_repeated_readings_converge_and_covariance_shrinks():
    ekf = ErrorStateEKF(ConstantVelocityModel(0, 0), make_state(), np.eye(12))
    target = make_state(rotvec=(0.2, -0.3, 0.4))
    for _ in range(200):
        ekf.update(ImuAttitude(), target[3:7], np.full(3, 0.01))
    assert np.allclose(state_minus(ekf.x, target)[DTH], 0, atol=1e-3)
    assert np.trace(ekf.P[DTH, DTH]) < 1e-3


def test_outlier_is_rejected_without_side_effects(rng):
    ekf = ErrorStateEKF(ConstantVelocityModel(0, 0), random_state(rng), 0.01 * np.eye(12))
    x, cov = ekf.x.copy(), ekf.P.copy()
    accepted, nis = ekf.update(Depth(), x[P][2] + 10, 0.001)
    assert not accepted and nis > 25
    assert np.array_equal(ekf.x, x) and np.array_equal(ekf.P, cov)
    assert ekf.update(Depth(), x[P][2] + 10, 0.001, gated=False)[0]


def test_covariance_stays_symmetric_positive_definite(params, rng):
    *_, (_, ekf) = simulate(HydroModel(params, ACCEL, ANG_ACCEL), 10_000, rng)
    assert np.array_equal(ekf.P, ekf.P.T)
    assert np.linalg.eigvalsh(ekf.P).min() > 0
    assert np.isclose(np.linalg.norm(ekf.x[3:7]), 1)


@pytest.mark.parametrize("hydro", [True, False])
def test_error_matches_the_reported_covariance(params, hydro):
    """NEES: over independent runs the squared error averages 12 if P is honest."""
    model = HydroModel(params, ACCEL, ANG_ACCEL) if hydro else ConstantVelocityModel(ACCEL, ANG_ACCEL)
    nees = []
    for seed in range(60):
        *_, (truth, ekf) = simulate(model, 200, np.random.default_rng(seed))
        e = state_minus(truth, ekf.x)
        nees.append(e @ np.linalg.solve(ekf.P, e))
    low, high = chi2.ppf([0.001, 0.999], 12 * len(nees)) / len(nees)
    assert low < np.mean(nees) < high


def test_physics_beats_constant_velocity_without_a_dvl(params):
    """The point of the model: knowing the thrust carries the estimate through a DVL dropout."""
    truth_model = HydroModel(params, 0, 0)
    errors = []
    for model in (HydroModel(params, ACCEL, ANG_ACCEL), ConstantVelocityModel(ACCEL, ANG_ACCEL)):
        x = make_state()
        ekf = ErrorStateEKF(model, x, 1e-4 * np.eye(12))
        for _ in range(300):
            tau = np.array([40.0, 0, -5.88, 0, 0, 0])
            x = truth_model.step(x, tau, 0.01)
            ekf.predict(tau, 0.01)
            ekf.update(ImuAttitude(), x[3:7], np.full(3, 1e-4))
        errors.append(np.linalg.norm(ekf.x[P] - x[P]))
    assert errors[0] < 0.05 and errors[1] > 1.0
