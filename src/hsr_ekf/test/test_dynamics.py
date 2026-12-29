"""Physical checks of each term, then derivatives against finite differences."""
import numpy as np
import pytest
import yaml
from conftest import CONFIG
from helpers import jacobian, random_state

from hsr_ekf.dynamics import Dynamics, coriolis_operator, load_params
from hsr_ekf.quaternions import quat_exp, quat_multiply, quat_to_R

LEVEL = np.array([0.0, 0.0, 0.0, 1.0])
REST = np.zeros(6)


def test_mass_matrix_is_symmetric_positive_definite(awkward_params):
    M = Dynamics(awkward_params).M
    assert np.array_equal(M, M.T)
    assert np.all(np.linalg.eigvalsh(M) > 0)


def test_rigid_body_kinetic_energy_matches_a_sum_of_point_masses():
    """M_RB from first principles: 1/2 nu^T M nu equals the energy of the particles."""
    from hsr_ekf.dynamics import VehicleParams, rigid_body_mass
    rng = np.random.default_rng(1)
    m, r = rng.uniform(0.5, 2, 20), rng.normal(size=(20, 3))
    inertia = sum(mi * (ri @ ri * np.eye(3) - np.outer(ri, ri)) for mi, ri in zip(m, r))
    zero = np.zeros(6)
    p = VehicleParams(m.sum(), m.sum(), inertia, m @ r / m.sum(), np.zeros(3), zero, zero, zero)
    nu = rng.normal(size=6)
    speeds = nu[:3] + np.cross(nu[3:], r)
    assert np.isclose(0.5 * nu @ rigid_body_mass(p) @ nu, 0.5 * m @ np.sum(speeds**2, axis=1))


def test_coriolis_does_no_work(awkward_params):
    M = Dynamics(awkward_params).M
    for nu in np.random.default_rng(2).normal(size=(50, 6)):
        assert abs(nu @ coriolis_operator(nu) @ M @ nu) < 1e-10


def test_drag_opposes_motion_in_both_directions(params):
    d = Dynamics(params)
    for sign in (1, -1):
        nu = sign * np.array([0.5, 0.2, 0.1, 0.3, 0.4, 0.6])
        assert np.all(d.drag(nu) * nu > 0)


def test_level_vehicle_at_rest_rises(params):
    """The pool needs a steady down force to hold depth, so the model must float."""
    d = Dynamics(params)
    assert d.acceleration(LEVEL, REST, np.zeros(6))[2] > 0
    hold = d.wrench(LEVEL, REST, REST)
    assert hold[2] / 9.80665 == pytest.approx(-0.6, abs=1e-6)
    assert np.allclose(np.delete(hold, 2), 0)


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("angle", [0.3, -0.3, 1.5])
def test_tilted_vehicle_turns_back_toward_level(params, axis, angle):
    tilt = np.zeros(3)
    tilt[axis] = angle
    accel = Dynamics(params).acceleration(quat_exp(tilt), REST, np.zeros(6))
    assert accel[3 + axis] * angle < 0


def test_restoring_matches_forces_applied_at_their_points(awkward_params):
    p, rng = awkward_params, np.random.default_rng(3)
    for _ in range(20):
        q = random_state(rng)[3:7]
        down = quat_to_R(q).T @ [0, 0, -9.80665]
        force = p.mass * down - p.displacement * down
        torque = np.cross(p.r_g, p.mass * down) + np.cross(p.r_b, -p.displacement * down)
        assert np.allclose(Dynamics(p).restoring(q), -np.concatenate([force, torque]), atol=1e-9)


def test_free_rigid_body_conserves_world_momentum(awkward_params):
    """With no water and no forces, momentum in the world frame must stay constant."""
    from dataclasses import replace

    from hsr_ekf.process import HydroModel
    zero = np.zeros(6)
    p = replace(awkward_params, displacement=awkward_params.mass, r_b=awkward_params.r_g,
                added_mass=zero, linear_drag=zero, quadratic_drag=zero)
    model = HydroModel(p, 0, 0)
    x = random_state(np.random.default_rng(4))

    def momentum(x):
        h, R = model.dynamics.M @ x[7:], quat_to_R(x[3:7])
        linear = R @ h[:3]
        return np.concatenate([linear, R @ h[3:] + np.cross(x[:3], linear)])

    start = momentum(x)
    for _ in range(500):
        x = model.step(x, zero, 0.01)
    assert np.allclose(momentum(x), start, rtol=1e-6)


def test_wrench_and_acceleration_are_inverses(awkward_params):
    d, rng = Dynamics(awkward_params), np.random.default_rng(5)
    x, nu_dot = random_state(rng), rng.normal(size=6)
    assert np.allclose(d.acceleration(x[3:7], x[7:], d.wrench(x[3:7], x[7:], nu_dot)), nu_dot)


@pytest.mark.parametrize("scale", [1.0, 5.0, 0.0])
def test_jacobians_match_finite_differences(awkward_params, scale):
    """Random attitudes, including fast motion and exactly zero velocity."""
    d, rng = Dynamics(awkward_params), np.random.default_rng(6)
    for _ in range(10):
        x, tau = random_state(rng, scale, scale), rng.normal(size=6)
        q, nu = x[3:7], x[7:]
        by_attitude, by_velocity = d.jacobians(q, nu)
        assert np.allclose(by_attitude, jacobian(
            lambda t: d.acceleration(quat_multiply(q, quat_exp(t)), nu, tau), np.zeros(3)), atol=1e-6)
        assert np.allclose(by_velocity, jacobian(
            lambda n: d.acceleration(q, n, tau), nu), atol=1e-5 if scale == 0 else 1e-6)


@pytest.mark.parametrize("key, bad", [
    ("mass", -1.0), ("r_g", [0, 0]), ("linear_drag", [0.1] + [0] * 5), ("added_mass", [float("nan")] * 6)])
def test_load_params_rejects_bad_files(tmp_path, key, bad):
    with open(CONFIG) as f:
        data = yaml.safe_load(f)
    data[key] = bad
    path = tmp_path / "bad.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        load_params(path)
    del data[key]
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(KeyError):
        load_params(path)
