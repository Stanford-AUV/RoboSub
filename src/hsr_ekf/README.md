# `hsr_ekf`: EKF with hydrodynamics

**Build type:** `ament_python` · **Status:** tested offline and in the simulator, never in the pool.
The stock `robot_localization` filter is still the default.

A quaternion error-state EKF that predicts with the vehicle's equation of motion and the thrust
being applied, instead of assuming constant velocity. It can run beside the stock filter or replace it. The
package also has a tool that fits the vehicle's coefficients to a bag, and control laws that use
the same model (not connected to the vehicle).

The mathematics is in [`DERIVATION.md`](../localization/DERIVATION.md). What the project needs from
other subteams is in [`TEAM_MEMO.md`](TEAM_MEMO.md).

## Run

```bash
ros2 launch main localization.py                     # stock filter only (default)
ros2 launch main localization.py estimator:=shadow   # stock in charge, hsr_ekf beside it
ros2 launch main localization.py estimator:=hsr      # hsr_ekf in charge
```

`main.py` and `sim_stack.py` pass the same argument through. On the vehicle:
`ESTIMATOR=shadow bash launch_sub.sh`.

| `estimator` | `/odometry/filtered`, `/accel/filtered`, TF `odom → base_link` | `/hsr_ekf/odometry/filtered` |
|---|---|---|
| `stock` | `robot_localization` | – |
| `shadow` | `robot_localization` | `hsr_ekf` (no TF) |
| `hsr` | `hsr_ekf` | – |

## `ekf_node` interface

| Subscribes | Type | Used as |
|---|---|---|
| `/imu/orientation` | `Imu` | attitude; the first message starts the filter |
| `/imu/angular_velocity` | `Vector3Stamped` | body rates, at most about 100 Hz |
| `/velocity` | `TwistWithCovarianceStamped` | DVL velocity; the node corrects for its position |
| `/position` | `PoseWithCovarianceStamped` | z only |
| `/thrusts` | `ThrustsStamped` | kgf; hold until the next message, as the motors do |
| `/set_pose` | `PoseWithCovarianceStamped` | restarts at that pose, at rest |

It publishes `odometry/filtered` (`Odometry`) and `accel/filtered` (`AccelWithCovarianceStamped`)
after every attitude message, about 100 Hz. If the IMU stops for 0.1 s it publishes the prediction at 50 Hz.

Behaviour to know about:

- A reading more than 5 sigma from the prediction is rejected. If a sensor is rejected for 0.5 s, its readings
  are used anyway until they agree again.
- A reading up to 0.1 s late is compared with where the vehicle was at that time; an older one is dropped.
- One stamp more than 1 s off is ignored. Five in a row mean the clock changed: the pose is kept and the
  velocities restart at zero.
- After `/set_pose`, heading drifts back to the IMU's heading, which is the only heading source.
- It believes `/thrusts`. If the thrusters are not really running (bench tests, `--no-thrust`), use `shadow`, not `hsr`.

## Files

```text
hsr_ekf/
  rotations.py, quaternions.py   rotation algebra
  state.py                       state layout, adding and subtracting errors
  dynamics.py                    equation of motion and its Jacobians; loads vehicle_model.yaml
  process.py                     prediction: hydro and constant-velocity models
  measurements/                  one module per sensor
  ekf.py                         predict and update
  estimator.py                   time stamps, thrust, rejected readings
  node.py                        ROS interface; the only module that imports ROS
  identify.py                    least-squares fit of the coefficients
  control.py                     feedforward and inverse dynamics (offline only)
config/vehicle_model.yaml        the vehicle: PLACEHOLDERS copied from the simulator
config/filter.yaml               noise and sensor positions
scripts/replay_bag.py            run the filter on a bag and compare
scripts/fit_bag.py               fit the coefficients to a bag
```

To add a sensor, add a module under `measurements/` and a callback in `node.py`. `ekf.py` does not change.

## Tuning

Sensor noise comes with each message, from [`sensors.yaml`](../hardware/hardware/sensors.yaml).
`filter.yaml` holds the rest. Tune from a bag, not by eye:

```bash
python3 src/hsr_ekf/scripts/replay_bag.py BAG
```

It prints the mean NIS of each sensor. The ideal is the sensor's dimension (3, or 1 for depth). Far
above: the filter is too confident, so raise that variance or the process noise. Far below: too cautious.

## Tests

```bash
cd src/hsr_ekf && python3 -m pytest test -q     # no ROS needed
```

`colcon test` runs them too. `test_config.py` fails if `vehicle_model.yaml` or `filter.yaml` stops matching
the simulator, the thruster layout, the PWM limits, or the DVL position.

## Simulator results

Prequal mission, RMS error against ground truth. In simulation the filter's vehicle model is the simulator's own, so
expect less in the pool until the coefficients are fitted. Position error is mostly the simulated IMU's heading drift (0.07 deg/s).

Both filters on the same run, stock filter in charge (`shadow`):

| Run | xy, m: stock / hsr | velocity, m/s: stock / hsr | body rate, rad/s: stock / hsr |
|---|---|---|---|
| 1 | 0.79 / 0.21 | 0.27 / 0.08 | 1.47 / 0.02 |
| 2 | 1.11 / 0.27 | 0.29 / 0.09 | 1.64 / 0.02 |
| 3 (stopped at 71 s) | 0.20 / 0.13 | 0.12 / 0.05 | 0.67 / 0.01 |

In run 3 the final position error was larger with hsr: 0.35 m against 0.17 m.

`hsr_ekf` in charge: xy 0.13 to 0.17 m, velocity 0.05 m/s, body rate 0.01 rad/s. One of these three runs reached the end of
the mission; the others were stopped by a time limit at 96 s and 72 s.

- **Yaw control.** With the stock filter in charge the vehicle starts spinning after its first turn. With `hsr_ekf` in charge it
  does not. A stock-only run with the computer otherwise idle did the same. Likely reason: the stock filter gets no gyro, so its body rates, which the PID damps with, are wrong.
- **DVL lost for 10 s** (replayed, 10 outages): the position error grows by 0.005 to 0.23 m with the hydrodynamic model, and by 0.7 to 3.2 m
  with `process_model: constant_velocity`.
- **Coefficient fit** (`fit_bag.py`, 147 s of simulated motion, the simulator's true DVL position): added mass -1.6, -22.7, -22.4 kg on
  surge, sway and heave, against -2.4, -24.2, -24.2 in the simulator. Quadratic drag came out within 13 % on those axes. Sway and heave added mass
  are off by about three standard errors, so real errors are larger than the printed ones. Linear drag and roll drag were not determined.
- **NIS is far below ideal** for attitude, gyro and DVL (0.3 or less, ideal 3): the noise settings are cautious for the simulator. Retune on a vehicle bag.

The simulator mounts the DVL lower than `filter.yaml` says. Pass its position when replaying or fitting a simulator bag:
`--set "dvl_offset=[-0.125, 0.0, -0.13]"` or `--dvl-offset -0.125 0 -0.13`.
