import numpy as np
import pytest
from helpers import error_jacobian, make_state, random_state

from hsr_ekf.process import ConstantVelocityModel, HydroModel, rk4_step
from hsr_ekf.quaternions import quat_error, quat_exp


@pytest.fixture(params=["constant_velocity", "hydro"])
def model(request, awkward_params):
    if request.param == "hydro":
        return HydroModel(awkward_params, 0.01, 0.01)
    return ConstantVelocityModel(0.5, 0.5)


def test_error_jacobian_is_first_order_accurate(model):
    """The gap to the numerical Phi must shrink as dt^2, at ordinary and large rates."""
    rng = np.random.default_rng(0)
    for rate in (0.0, 0.3, 3.0):
        for _ in range(5):
            x, tau = random_state(rng, 0.5, rate), 10 * rng.normal(size=6)
            gap = [np.abs(model.error_jacobian(x, tau, dt)
                          - error_jacobian(lambda s: model.step(s, tau, dt), x)).max()
                   for dt in (4e-3, 2e-3)]
            assert gap[1] < 1e-9 or 3.0 < gap[0] / gap[1] < 5.0


def test_step_keeps_the_quaternion_unit_length(model):
    x = random_state(np.random.default_rng(1))
    for _ in range(1000):
        x = model.step(x, np.zeros(6), 0.02)
    assert abs(np.linalg.norm(x[3:7]) - 1) < 1e-12


def test_constant_rate_turn_reaches_the_exact_attitude():
    x, w = make_state(w=[0.2, -0.1, 0.5]), np.array([0.2, -0.1, 0.5])
    model = ConstantVelocityModel(0, 0)
    for _ in range(100):
        x = model.step(x, None, 0.02)
    assert np.linalg.norm(quat_error(quat_exp(2.0 * w), x[3:7])) < 1e-9


def test_facing_left_and_moving_forward_goes_left():
    x = ConstantVelocityModel(0, 0).step(make_state(rotvec=[0, 0, np.pi / 2], v=[0.5, 0, 0]), None, 1.0)
    assert np.allclose(x[:3], [0, 0.5, 0])


def test_rk4_stays_on_a_circle_where_euler_drifts():
    """60 s yaw turn at mission speed, at 50 Hz: the exact path is a circle of radius v / w."""
    v, w, dt, steps = 0.5, 0.5, 0.02, 3000
    exact = (v / w) * np.array([np.sin(w * dt * steps), 1 - np.cos(w * dt * steps)])
    model = ConstantVelocityModel(0, 0)
    rk4 = euler = make_state(v=[v, 0, 0], w=[0, 0, w])
    for _ in range(steps):
        rk4 = rk4_step(model._derivative, rk4, None, dt)
        euler = euler + dt * model._derivative(euler, None)
    assert np.linalg.norm(rk4[:2] - exact) < 1e-6
    assert np.linalg.norm(euler[:2] - exact) > 1e-3


def test_noise_grows_with_time_and_only_enters_velocity(model):
    Q = model.noise(0.02)
    assert np.allclose(model.noise(0.04), 2 * Q)
    assert np.all(Q[:6] == 0) and np.all(np.diag(Q)[6:] > 0)


def test_negative_noise_is_rejected():
    with pytest.raises(ValueError):
        ConstantVelocityModel(-1.0, 0.0)
