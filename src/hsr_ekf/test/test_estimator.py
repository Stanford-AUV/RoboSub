import numpy as np
import pytest
from conftest import CONFIG
from helpers import make_state

from hsr_ekf.dynamics import load_thrusters
from hsr_ekf.estimator import MAX_REJECTED, Estimator
from hsr_ekf.measurements import Depth, Dvl, Gyro, ImuAttitude
from hsr_ekf.process import HydroModel
from hsr_ekf.state import DV, P, V, state_minus

LEVEL = np.array([0.0, 0, 0, 1])
FORWARD = np.array([1.0, -1, 1, -1, 0, 0, 0, 0]) * -1


@pytest.fixture
def est(params):
    sensors = {"depth": Depth(), "dvl": Dvl([-0.125, 0, -0.03]), "gyro": Gyro(), "attitude": ImuAttitude()}
    est = Estimator(HydroModel(params, 0.02, 0.02), sensors, *load_thrusters(CONFIG),
                    initial_std=np.repeat([0.01, 0.05, 0.1, 0.1], 3))
    est.reset(10.0, np.zeros(3), LEVEL)
    return est


def test_readings_before_the_first_pose_are_ignored(est):
    est.ekf = None
    assert not est.measure("depth", 10.0, 1.0, 0.001)


def test_forward_thrust_moves_the_estimate_forward(est):
    est.set_thrusts(10.0, FORWARD)
    est.predict_to(10.4)
    assert est.ekf.x[V][0] > 0.1 and est.time == 10.4


def test_thrust_is_clipped_to_what_the_hardware_delivers(est):
    est.set_thrusts(10.0, 100 * FORWARD)
    big = est._tau.copy()
    est.set_thrusts(10.0, 2 * FORWARD)
    assert np.allclose(big, est._tau)


def test_non_finite_thrust_is_ignored(est):
    est.set_thrusts(10.0, FORWARD)
    before = est.tau(10.0)
    est.set_thrusts(10.0, FORWARD * np.nan)
    assert np.array_equal(est.tau(10.0), before)


def test_stale_thrust_counts_as_zero(est):
    est.set_thrusts(10.0, FORWARD)
    est.predict_to(10.5)
    moving = est.ekf.x[V][0]
    est.predict_to(10.9)
    assert est.ekf.x[V][0] < moving


def test_gap_is_split_into_short_steps(est, params):
    est.set_thrusts(10.0, FORWARD)
    fine = est.ekf.x
    for _ in range(400):
        fine = est.process.step(fine, est._tau, 0.001)
    est.predict_to(10.4)
    assert np.allclose(est.ekf.x, fine, atol=1e-5)


def test_late_reading_is_used_if_recent_and_dropped_if_old(est):
    est.predict_to(10.5)
    assert est.measure("depth", 10.45, 0.0, 0.001)
    before = est.ekf.x.copy()
    assert not est.measure("depth", 10.2, 0.0, 0.001)
    assert np.array_equal(est.ekf.x, before) and est.time == 10.5


@pytest.mark.parametrize("bad", [np.nan, np.inf])
def test_non_finite_reading_is_dropped(est, bad):
    assert not est.measure("dvl", 10.01, np.array([0.1, bad, 0.0]), np.full(3, 0.01))
    assert np.all(np.isfinite(est.ekf.x)) and np.all(np.isfinite(est.ekf.P))


@pytest.mark.parametrize("t", [500.0, 1.0])
def test_clock_jump_keeps_the_pose_and_stops(est, t):
    est.reset(10.0, np.array([1.0, 2, 3]), LEVEL)
    est.set_thrusts(10.0, FORWARD)
    est.predict_to(10.4)
    x = est.ekf.x.copy()
    assert est.predict_to(t)
    assert np.allclose(est.ekf.x[:7], x[:7]) and np.all(est.ekf.x[7:] == 0) and est.time == t


def test_spike_is_rejected_but_a_lasting_change_gets_through(est):
    assert not est.measure("depth", 10.0, 50.0, 0.001)
    assert est.ekf.x[P][2] == 0
    used = [est.measure("depth", 10.0 + 0.01 * i, 50.0, 0.001) for i in range(1, MAX_REJECTED + 1)]
    assert used == [False] * (MAX_REJECTED - 1) + [True]
    assert est.rejected["depth"] == 0


def test_tracks_a_simulated_run(est, params):
    """Truth and filter share the model; noisy readings arrive at their real rates."""
    rng = np.random.default_rng(3)
    truth, model = make_state(), HydroModel(params, 0, 0)
    for i in range(1, 2001):
        t = 10 + 0.01 * i
        thrust = FORWARD * np.sin(0.01 * i) + np.array([0, 0, 0, 0, 1, 1, 1, 1]) * 0.147
        est.set_thrusts(t - 0.01, thrust)
        truth = model.step(truth, est._tau, 0.01)
        est.measure("attitude", t, truth[3:7], np.array([1e-5, 1e-5, 0.05]))
        if i % 10 == 0:
            slip = np.cross(truth[10:], [-0.125, 0, -0.03])
            est.measure("dvl", t, truth[V] + slip + rng.normal(0, 0.1, 3), np.full(3, 0.01))
        if i % 5 == 0:
            est.measure("depth", t, truth[2] + rng.normal(0, 0.03), 0.001)
    # x and y have no absolute sensor, so judge the error by the reported uncertainty.
    error = state_minus(truth, est.ekf.x)
    assert np.all(np.abs(error) < 4 * np.sqrt(np.diag(est.ekf.P)))
    assert abs(error[2]) < 0.03 and np.linalg.norm(error[DV]) < 0.1
