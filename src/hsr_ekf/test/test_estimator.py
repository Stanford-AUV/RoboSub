import os
from dataclasses import replace

import numpy as np
import pytest
import yaml
from conftest import CONFIG
from helpers import make_state

from hsr_ekf.dynamics import load_thrusters
from hsr_ekf.estimator import JUMPS_TO_RESET, Estimator
from hsr_ekf.measurements import Depth, Dvl, Gyro, ImuAttitude
from hsr_ekf.process import HydroModel
from hsr_ekf.quaternions import quat_exp
from hsr_ekf.state import DTH, DV, P, V, W, state_minus

FILTER = os.path.join(os.path.dirname(CONFIG), "filter.yaml")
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
    big = est.tau.copy()
    est.set_thrusts(10.0, 2 * FORWARD)
    assert np.allclose(big, est.tau)


def test_malformed_thrust_is_ignored(est):
    est.set_thrusts(10.0, FORWARD)
    before = est.tau.copy()
    assert not est.set_thrusts(10.0, FORWARD * np.nan)
    assert not est.set_thrusts(10.0, FORWARD[:6])
    assert np.array_equal(est.tau.copy(), before)


def test_gap_is_split_into_short_steps(est, params):
    est.set_thrusts(10.0, FORWARD)
    fine = est.ekf.x
    for _ in range(400):
        fine = est.process.step(fine, est.tau, 0.001)
    est.predict_to(10.4)
    assert np.allclose(est.ekf.x, fine, atol=1e-5)


def test_late_reading_is_used_if_recent_and_dropped_if_old(est):
    est.predict_to(10.5)
    assert est.measure("depth", 10.45, 0.0, 0.001)
    before = est.ekf.x.copy()
    assert not est.measure("depth", 10.2, 0.0, 0.001)
    assert np.array_equal(est.ekf.x, before) and est.time == 10.5


def test_late_attitude_is_compared_with_the_attitude_it_measured(est):
    """The attitude arrives 20 ms after the gyro while the vehicle spins at 3 rad/s."""
    est.ekf.x[W] = [0, 0, 3]
    for i in range(1, 100):
        t = 10 + 0.01 * i
        est.measure("gyro", t, np.array([0.0, 0, 3]), np.full(3, 1e-4))
        late = quat_exp(np.array([0, 0, 3 * (t - 0.02 - 10)]))
        assert est.measure("attitude", t - 0.02, late, np.full(3, 1e-6))
    assert np.abs(state_minus(est.ekf.x, make_state(rotvec=(0, 0, 3 * 0.99)))[DTH]).max() < 0.002


@pytest.mark.parametrize("bad", [np.nan, np.inf])
def test_non_finite_reading_is_dropped(est, bad):
    assert not est.measure("dvl", 10.01, np.array([0.1, bad, 0.0]), np.full(3, 0.01))
    assert np.all(np.isfinite(est.ekf.x)) and np.all(np.isfinite(est.ekf.P))


def test_one_bad_stamp_is_ignored(est):
    est.set_thrusts(10.0, FORWARD)
    est.predict_to(10.4)
    x = est.ekf.x.copy()
    for bad in (0.0, 500.0):
        assert not est.measure("depth", bad, 0.0, 0.001)
        assert est.measure("depth", 10.4, x[2], 0.001)
    assert np.allclose(est.ekf.x, x) and est.time == 10.4


@pytest.mark.parametrize("t", [500.0, 1.0])
def test_clock_change_keeps_the_pose_and_stops(est, t):
    est.reset(10.0, np.array([1.0, 2, 3]), LEVEL)
    est.set_thrusts(10.0, FORWARD)
    est.predict_to(10.4)
    x = est.ekf.x.copy()
    assert [est.predict_to(t) for _ in range(JUMPS_TO_RESET)] == [False] * (JUMPS_TO_RESET - 1) + [True]
    assert np.allclose(est.ekf.x[:7], x[:7]) and np.all(est.ekf.x[7:] == 0) and est.time == t


def test_spike_is_rejected_but_a_lasting_change_is_followed(est):
    for i in range(1, 300):
        t = 10.0 + 0.02 * i
        spike = est.measure("depth", t, 50.0, 0.001) if i == 20 else None
        assert not spike
        est.measure("depth", t, 0.0, 0.001)
    assert abs(est.ekf.x[P][2]) < 0.01
    for i in range(300, 450):
        est.measure("depth", 10.0 + 0.02 * i, 5.0, 0.001)
    assert abs(est.ekf.x[P][2] - 5.0) < 0.05


def test_tracks_a_simulated_run(est, params):
    """Truth and filter share the model; noisy readings arrive at their real rates."""
    rng = np.random.default_rng(3)
    truth, model = make_state(), HydroModel(params, 0, 0)
    for i in range(1, 2001):
        t = 10 + 0.01 * i
        thrust = FORWARD * np.sin(0.01 * i) + np.array([0, 0, 0, 0, 1, 1, 1, 1]) * 0.147
        est.set_thrusts(t - 0.01, thrust)
        truth = model.step(truth, est.tau, 0.01)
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


@pytest.mark.parametrize("case", ["no thrust delivered", "thrust in newtons", "low centre of gravity"])
def test_a_wrong_model_does_not_overrule_the_dvl(params, case):
    """The shipped tuning, on a vehicle that differs from vehicle_model.yaml."""
    with open(FILTER) as f:
        s = yaml.safe_load(f)["/**"]["ros__parameters"]
    noise = s["accel_noise"], s["ang_accel_noise"], s["attitude_noise"]
    sensors = {"dvl": Dvl(s["dvl_offset"]), "gyro": Gyro(), "attitude": ImuAttitude()}
    est = Estimator(HydroModel(params, *noise), sensors, *load_thrusters(CONFIG), s["initial_std"])
    plant = replace(params, r_g=params.r_g - [0, 0, 0.02]) if "gravity" in case else params
    delivered = {"no thrust delivered": 0.0, "thrust in newtons": 1 / 9.80665}.get(case, 1.0)
    plant, truth, used = HydroModel(plant, 0, 0), make_state(), 0
    est.reset(0.0, truth[P], LEVEL)
    for i in range(1, 2001):
        t = 0.01 * i
        est.set_thrusts(t - 0.01, 1.4 * FORWARD * (1 if delivered == 0 else np.sin(0.5 * t)))
        truth = plant.step(truth, delivered * est.tau + [0, 0, params.net_weight, 0, 0, 0], 0.01)
        est.measure("gyro", t, truth[10:], np.full(3, s["gyro_variance"]))
        est.measure("attitude", t, truth[3:7], np.array([1e-5, 1e-5, 0.05]))
        if i % 20 == 0:
            slip = np.cross(truth[10:], s["dvl_offset"])
            used += est.measure("dvl", t, truth[V] + slip, np.full(3, s["min_dvl_variance"]))
    assert used == 100
    assert np.linalg.norm(est.ekf.x[:2] - truth[:2]) < 0.6
