# `hsr_ekf`: EKF with hydrodynamics

**Build type:** `ament_python` · **Status:** tested offline and in the simulator, never in the pool.
The stock `robot_localization` filter is still the default.

- [Summary](#summary)
- [The filter in equations](#the-filter-in-equations), with the full derivation in [`DERIVATION.md`](../localization/DERIVATION.md)
- [Run](#run), [interface](#ekf_node-interface), [files](#files), [tuning](#tuning), [tests](#tests)
- [Simulator results](#simulator-results)
- [`TEAM_MEMO.md`](TEAM_MEMO.md): what the project needs from each subteam

## Summary

*30 December 2026*

We built a new filter that estimates where the sub is and how it is moving. In the simulator it is
clearly more accurate than the one we use now. It has not been tested on the real sub, so the current
filter stays the default.

**What is different.** The current filter assumes the sub keeps moving the way it was just moving. The
new one knows the thrust being applied and how water pushes back, so it can predict the motion. It also
uses the gyro, which the current filter does not.

**What we built**

- The filter, which can run beside the current one or replace it.
- A tool that works out the sub's drag and added mass (the water it has to push along) from a recording.
- A tool that replays a recording through the filter, and scores it when the true position is known.
- Control laws that use the same physics. These are not connected to the sub.
- The full derivation and 139 passing tests.

**What we saw in the simulator**

- Position error over two full missions was 0.21 and 0.27 m, against 0.79 and 1.11 m for the current filter.
- When the DVL (the speed sensor) cut out for 10 seconds, the new filter gained at most 0.23 m of error.
  Without the physics, it gained 0.7 to 3.2 m.
- With the current filter in charge, the simulated sub started spinning after its first turn. With the new
  one, it did not.

These numbers are optimistic, because the filter uses the simulator's own values for the sub.

**Problems we fixed**

- Two Gazebo bugs were making the simulated sub move wrongly.
- Our filter was rejecting slightly late sensor readings during fast turns.

**What still needs doing**

- **Real numbers for the sub:** mass, centre of gravity, centre of buoyancy and exact DVL position. We are
  using the simulator's guesses for now.
- **Real data:** the filter has never run on a pool recording or on the Orin.
- **Safety fix by Controls:** if the PID or thrust allocator crashes, the motors keep running at their last
  command. We found this by reading the code.
- **Review:** the math and code need a team check before merging to `main`.

**Next step.** Run the new filter beside the current one in the pool, without letting it control anything,
and compare the two.

## The filter in equations

The filter is a quaternion error-state EKF. This is the short version; every step is derived in
[`DERIVATION.md`](../localization/DERIVATION.md).

**State.** Position $p$ (world), attitude $q$, and body velocities $v$, $\omega$, with
$\nu = [v;\omega]$ and $R = R(q)$. The covariance $P$ describes the 12 errors
$\delta x = [\delta p, \delta\theta, \delta v, \delta\omega]$.

**Vehicle model.** Inertia with added mass, Coriolis, drag, and weight and buoyancy balance the thrust:

```math
M\dot\nu + C(\nu)\nu + D(\nu)\nu + g(q) = \tau
```

**Predict.** Integrate the motion, and grow the uncertainty with the Jacobian $F$ of that same motion:

```math
\dot p = Rv, \qquad \dot q = \tfrac12\,q\otimes[\omega;0], \qquad
\dot\nu = M^{-1}\left(\tau - C(\nu)\nu - D(\nu)\nu - g(q)\right)
```

```math
\Phi = I + F\,\Delta t, \qquad P \leftarrow \Phi P\Phi^T + Q_d
```

**Update.** Compare each reading $z$ with its prediction $h(x)$, and correct by the gain $K$:

```math
y = z - h(x), \qquad S = HPH^T + \mathcal R, \qquad K = PH^TS^{-1}, \qquad x \leftarrow x\oplus Ky
```

```math
P \leftarrow G\left[(I-KH)P(I-KH)^T + K\mathcal RK^T\right]G^T
```

For attitude, $y$ is the rotation from the predicted to the measured attitude. A reading is rejected when
$y^TS^{-1}y > 25$.

| To read about | `DERIVATION.md` |
|---|---|
| Kinematics and dynamics | Sections 2 and 3 |
| Jacobians $F$ and $H$ | Sections 4 and 7 |
| Predict and update | Sections 5 and 6 |
| Control laws | Section 8 |
| Fitting the coefficients | Section 9 |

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
