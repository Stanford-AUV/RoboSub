from dataclasses import replace

import numpy as np
from helpers import make_state, random_state

from hsr_ekf.control import feedforward, inverse_dynamics, pd_gains
from hsr_ekf.dynamics import Dynamics
from hsr_ekf.process import HydroModel
from hsr_ekf.quaternions import quat_to_R
from hsr_ekf.state import state_minus

ZERO = np.zeros(3)


def hold(dynamics, x, p_d, q_d, gains, rotation_gains):
    return inverse_dynamics(dynamics, x, p_d, q_d, ZERO, ZERO, ZERO, ZERO, gains, rotation_gains)


def test_feedforward_at_rest_and_level_only_cancels_buoyancy(params):
    tau = feedforward(Dynamics(params), np.array([0, 0, 0, 1.0]), ZERO, ZERO, ZERO, ZERO, ZERO)
    assert np.allclose(tau, [0, 0, params.net_weight, 0, 0, 0])


def test_feedforward_alone_follows_a_turning_path(awkward_params):
    """Circle at constant speed, nose along the path. Start on it; the wrench keeps us on it."""
    model = HydroModel(awkward_params, 0, 0)
    speed, rate, dt = 0.5, 0.4, 0.005
    x = make_state(v=(speed, 0, 0), w=(0, 0, rate))
    for i in range(400):
        yaw = rate * i * dt
        v_d = speed * np.array([np.cos(yaw), np.sin(yaw), 0])
        a_d = speed * rate * np.array([-np.sin(yaw), np.cos(yaw), 0])
        tau = feedforward(model.dynamics, x[3:7], x[10:], v_d, a_d, np.array([0, 0, rate]), ZERO)
        x = model.step(x, tau, dt)
    yaw, radius = rate * 400 * dt, speed / rate
    assert np.allclose(x[:3], [radius * np.sin(yaw), radius * (1 - np.cos(yaw)), 0], atol=5e-3)


def test_inverse_dynamics_gives_the_commanded_acceleration_at_any_state(awkward_params, rng):
    d = Dynamics(awkward_params)
    for _ in range(20):
        x, a, alpha = random_state(rng), rng.normal(size=3), rng.normal(size=3)
        zero = (0.0, 0.0)
        tau = inverse_dynamics(d, x, ZERO, x[3:7], ZERO, ZERO, a, alpha, zero, zero)
        nu_dot = d.acceleration(x[3:7], x[7:], tau)
        # World acceleration = R (v_dot + w x v).
        R_a = nu_dot[:3] + np.cross(x[10:], x[7:10])
        assert np.allclose(quat_to_R(x[3:7]) @ R_a, a)


def step_response(controller, plant, wn=1.0, zeta=0.8, seconds=8, dt=0.01):
    gains = pd_gains(wn, zeta), pd_gains(2.0, 1.0)
    x, target = make_state(rotvec=(0, 0, 0.8)), make_state(p=(1, -0.5, 0.3), rotvec=(0, 0, 0.8))
    errors = []
    for _ in range(int(seconds / dt)):
        errors.append(state_minus(target, x))
        x = plant.step(x, hold(controller, x, target[:3], target[3:7], *gains), dt)
    return dt * np.arange(len(errors)), np.array(errors)


def test_step_response_matches_the_chosen_bandwidth_and_damping(awkward_params):
    plant = HydroModel(awkward_params, 0, 0)
    t, errors = step_response(plant.dynamics, plant)
    wd = np.sqrt(1 - 0.8 ** 2)
    ideal = np.exp(-0.8 * t) * (np.cos(wd * t) + 0.8 / wd * np.sin(wd * t))
    assert np.allclose(errors[:, 0], ideal, atol=0.02)


def test_wrong_coefficients_slow_it_down_but_do_not_destabilise(awkward_params):
    plant = HydroModel(awkward_params, 0, 0)
    for factor in (0.8, 1.2):
        guess = replace(awkward_params, added_mass=factor * awkward_params.added_mass,
                        linear_drag=factor * awkward_params.linear_drag,
                        quadratic_drag=factor * awkward_params.quadratic_drag)
        _, errors = step_response(Dynamics(guess), plant)
        assert np.linalg.norm(errors[-1, :6]) < 0.02
