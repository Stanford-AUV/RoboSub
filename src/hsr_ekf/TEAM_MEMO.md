# Memo: what the hydrodynamic EKF needs from other subteams

**From:** Lam Phan · **Branch:** `HSR-EKF` · **Date:** 30 December 2026

The new filter is written and tested offline and in the simulator. It is not ready to fly,
because its vehicle numbers are still guesses, and several problems it depends on live in other
subteams' code or hardware. This memo lists them, most important first. Line numbers are for this
branch. "Read" means found by reading the code; nothing here was measured on the vehicle unless
it says so.

## Needed before the first pool test

| # | Who | Request | Why |
|---|---|---|---|
| 1 | Mechanical | Mass; displaced volume (or net buoyancy); centre of gravity; centre of buoyancy; inertia; and where `base_link` is on the hull | Every number in `config/vehicle_model.yaml` is a copy of the simulator's guess |
| 2 | Pool / launch | Share the bag `run_20260712_132138`, and record the runs listed below | No vehicle bag has been available, so the filter has never seen real data |
| 3 | Electrical | Confirm the thruster unit is **kgf**, and give the real battery voltage range | A wrong unit is a factor of 9.8 in every force |
| 4 | Localization, everyone | Review [`DERIVATION.md`](../localization/DERIVATION.md) | The filter is only as good as this derivation |

**Runs to record**, started with `ESTIMATOR=shadow bash launch_sub.sh`, so the new filter runs without controlling
anything:

1. Two minutes at rest, floating. Gives sensor noise and drift.
2. Drive up to speed, then command zero and coast, once per axis. Gives drag. Nobody touches the vehicle: a push is
   a force the fit cannot see.
3. Each axis back and forth at two speeds, about one minute each, in open water. Gives added mass.
4. A square that ends where it started. Gives position drift.

`scripts/fit_bag.py` turns runs 2 and 3 into coefficients, each with a standard error.
It needs the DVL's delay (Hardware 4) and position (Hardware 2). In simulation, an unknown 0.1 s delay gave the drag the wrong sign, and
0.1 m of error in the DVL's height more than halved the fitted sway added mass.

## Controls

1. **The PID subtracts velocities in different frames.** Desired velocity is in the world frame,
   measured velocity is in the body frame, and `State.__sub__` subtracts them directly
   (`control/utils/state.py:116`, `:118`). At yaw 180° the damping term has the wrong sign. The effect
   is small today because `kD_position` is 0.02, but it grows as soon as anyone raises that gain.
   Fix: rotate the measured velocity to world for the force, and the desired rate to body for the torque.
2. **SAFETY: a dead PID or allocator leaves the motors running.** `thrust_generator` republishes the last wrench at
   60 Hz forever, and `thrusters` republishes the last PWM at 100 Hz forever, so the arduino's 0.5 s failsafe never sees
   silence. Both nodes need a timeout on their input. When they have one, the filter should copy it.
3. **Combined commands are not delivered.** Each axis is limited alone (4 kgf, 1 kgf m), but the PWM
   clip limits each thruster to about 1.9 kgf. Calculated: surge 4 with sway 4 delivers 2.65 and 2.65;
   heave 4 with roll 1 and pitch 1 delivers 1.87, 0.40 and 0.58. Fix: scale the whole wrench down so that no
   thruster exceeds its limit.
4. **Surge and sway tilt the vehicle.** `thrusters.yaml` sets the height of thrusters 0–3 to zero, but
   they are mounted at +0.0925 m. Full surge applies about 0.37 kgf m of pitch the allocator does not
   know about. The filter uses the real heights; the controller could too.
5. **Latency.** Command to PWM passes four unsynchronized timers (60, 60, 100 and 100 Hz): about 27 ms on average
   and 53 ms at worst, calculated from the periods. Computing on arrival instead of on a timer
   removes most of it. `/wrench` also has no time stamp, so the delay cannot be seen in a bag.
6. **Debug prints.** 7 lines per PID tick, about 420 lines per second in the log
   (`utils/pid.py:205-209`, `utils/state.py:105-110`). Cheap, but they bury real messages.
7. **`pid.yaml` comments disagree with its values:** the z integral clamp is 10, not 100; the
   feedforward is −0.5, not −0.75. Which is intended?
8. **Model-based control needs an acceleration.** `/desired/pose` has pose and velocity only. The spline in
   planning already has the second derivative.

9. **In the simulator, the vehicle spins after its first turn when the stock filter is in charge.** The stock filter gets no gyro, and its
   body-rate error was about 1.5 rad/s in the two complete runs. The PID damps with that rate, which is the likely cause. It does not happen with `hsr_ekf`
   in charge. Does the real vehicle do this? If so, adding `/imu/angular_velocity` to `ekf.yaml` is worth trying.

## Hardware

1. **DVL noise can be reported as almost zero.** `dvl.py` uses one error reading, squared, as its variance
   (`_build_twist_cov`). A lucky reading near zero tells any filter to trust that sample completely.
   The new filter applies a minimum. The stock filter does not. Please set a floor in `dvl.py`.
2. **The DVL position is recorded twice, differently:** (−0.125, 0, −0.03) in `sensors.yaml` and
   (−0.105, 0, −0.0625) in the launch file's TF. Please measure it.
3. **The DVL's own offset correction does nothing,** because no launched node publishes `/angular`. The new
   filter makes that correction itself. Please do not enable both: the correction would be applied twice.
4. **DVL readings are stamped when they are received,** not when they were measured. What is its delay?
5. **Battery voltage never reaches the thrust conversion.** `thrusters` listens on `/sensors`, but the
   voltage is on `/arduino/sensors`, so 14.8 V is always assumed (`preflight.py` warns about this).
6. **Heading is zeroed on the first IMU message,** before the 20 s settling time in `launch_sub.sh` rather than after.
7. **`ekf_watchdog` cannot work:** it listens to `/rotation`, which no launched node publishes, and it is in no launch file itself. Repair or delete?
8. **One bad depth reading can switch depth off for the whole run.** `depth_sensor.py` drops any reading more than 1 m from
   the last accepted one and never gives up, so a wrong first reading, or a dropout during a fast dive, blocks every
   later one. Fix: accept the new value after a few rejections in a row.
9. **Where is the pressure port relative to `base_link`?** When the vehicle pitches, the offset looks like a depth change.

## Simulation

1. **The drag and added-mass values have no real source,** and the filter copies them. When fitted values
   exist, both should read `config/vehicle_model.yaml`. Until then `test_config.py` fails if they differ.
2. **This branch adds `/imu/angular_velocity` to the simulated IMU,** because the real driver publishes it.
   Please review that change in `simulation/nodes/imu.py`.
3. **The simulator does not limit thrust,** while the vehicle clips each thruster at about 1.9 kgf. Combined commands work
   better in the simulator than they will in the pool.
4. **Two Gazebo bugs made the simulated vehicle move wrongly.** Both are fixed upstream but not yet in a release, so this branch rebuilds
   the two plugins in `docker/sim-humble.Dockerfile`. *Ask:* review that step, and make the mission test also check that roll and pitch stay small.
   - Buoyancy (gz-math 7.7.0, fixed in gz-math pull request 852): a level hull partly out of the water gets a centre of buoyancy metres to
     kilometres away. Started at z = 0, Gazebo crashed. Started 5 cm lower, the vehicle spun at about 60 rad/s and tumbled through the whole mission.
   - Added-mass Coriolis force (gz-sim 8.16.0, fixed in gz-sim pull request 4375): wrong sign, so turning while moving gains energy.
   - CI on 30 November installed gz-math 7.7.0 and gz-sim 8.15.0 and passed. The mission test would not notice a tumbling vehicle, because it only checks
     the dive, the distance and the EKF position at one point.
5. **`/odometry/ground_truth` had spikes in angular velocity** whenever Gazebo's quaternion changed sign. Fixed in this branch (`ground_truth.py`).
6. **The simulated DVL is mounted at z = −0.13,** which matches neither hardware value.

## Launch and repository

1. **`tools/symlink_yamls.sh` is missing on `main`,** so `build.sh` and `launch_sub.sh` stop at that line. It
   exists on `malti/cleanup` and `pooltest-11-01`. Likely cause: `.gitignore` ignores every folder named
   `tools/` or `docs/`, so new files there are left out without a warning.
2. **`malti/cleanup` changes files this branch also uses.** A trial merge conflicts in four files: `.gitignore`,
   `README.md`, `src/localization/README.md` and `src/main/launch/localization.py`. Each conflict is a few lines. That
   branch also deletes `fake_localizer`, moves `ekf.yaml`, and makes `localization` a package. Which should merge first?
3. **`record_important.sh` lists topics that no longer exist.** It should record at least `/thrusts`, `/velocity`,
   `/position`, `/imu/orientation`, `/imu/angular_velocity` and both odometry topics.

## Decisions for the team

1. **Heading.** With no camera correction, heading drifts at the IMU's rate (about 4° per minute in the static log),
   and position error follows it. Is heading correction in scope for this filter?
2. **IMU attitude and gyro together.** The Xsens attitude is already computed from the gyro, so using both counts
   some information twice. Options: keep both (now), drop the attitude's heading, or estimate a gyro bias.
3. **When does it take over?** Proposal: `shadow` for at least two pool days, then `hsr` once it has lower drift than the stock
   filter on the square run in both.
