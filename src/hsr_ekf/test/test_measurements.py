import numpy as np
import pytest
from helpers import jacobian, make_state, random_state

from hsr_ekf.measurements import Depth, Dvl, Gyro, ImuAttitude
from hsr_ekf.quaternions import quat_exp, quat_multiply, quat_to_R
from hsr_ekf.state import P, Q, V, W, state_plus

OFFSET = np.array([-0.125, 0.04, -0.03])
VARIANCE = np.array([1e-5, 1e-5, 0.05])  # world axes: tight tilt, loose heading
SENSORS = {
    "depth": (Depth(OFFSET), lambda x: x[P][2] + (quat_to_R(x[Q]) @ OFFSET)[2]),
    "dvl": (Dvl(OFFSET), lambda x: x[V] + np.cross(x[W], OFFSET)),
    "gyro": (Gyro(), lambda x: x[W]),
    "attitude": (ImuAttitude(), lambda x: x[Q]),
}


@pytest.mark.parametrize("name", SENSORS)
def test_zero_innovation_and_jacobian(name, rng):
    sensor, truth = SENSORS[name]
    for _ in range(20):
        x = random_state(rng)
        variance = 0.01 if name == "depth" else VARIANCE
        y, H, R = sensor.linearize(x, truth(x), variance)
        assert np.allclose(y, 0, atol=1e-12)
        assert H.shape == (len(y), 12) and R.shape == (len(y), len(y))
        # Moving the truth by dx moves the innovation by H dx.
        numeric = jacobian(lambda dx: sensor.linearize(x, truth(state_plus(x, dx)), variance)[0], np.zeros(12))
        assert np.allclose(H, numeric, atol=1e-7)


def test_dvl_sees_sideways_motion_when_yawing_in_place():
    x = make_state(w=(0, 0, 1))
    y, _, _ = Dvl([-0.125, 0, -0.03]).linearize(x, np.zeros(3), VARIANCE)
    assert np.allclose(-y, [0, -0.125, 0])


def test_attitude_ignores_the_quaternion_sign():
    x = make_state(rotvec=(0.1, 0.2, 3.0))
    y, _, _ = ImuAttitude().linearize(x, -x[Q], VARIANCE)
    assert np.allclose(y, 0, atol=1e-12)


def test_heading_noise_stays_about_the_vertical_when_pitched():
    # Nose straight down: world up lies along body -x, so the loose axis is body x.
    x = make_state(rotvec=(0, np.pi / 2, 0))
    _, _, R = ImuAttitude().linearize(x, x[Q], VARIANCE)
    assert np.allclose(np.diag(R), [0.05, 1e-5, 1e-5])


def test_attitude_covariance_matches_sampled_noise(rng):
    variance = np.array([1e-4, 2e-4, 9e-4])
    x = make_state(rotvec=(0.4, -0.7, 1.1))
    sensor = ImuAttitude()
    noise = rng.normal(size=(20000, 3)) * np.sqrt(variance)
    ys = [sensor.linearize(x, quat_multiply(quat_exp(n), x[Q]), variance)[0] for n in noise]
    assert np.allclose(np.cov(np.array(ys).T), sensor.linearize(x, x[Q], variance)[2], atol=3e-5)
