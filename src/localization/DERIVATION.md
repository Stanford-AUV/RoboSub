# Derivation: vehicle model, EKF, and model-based control

The mathematics implemented in [`hsr_ekf`](../hsr_ekf/README.md). Each section names the
function that implements it and the test that checks it. **Draft for team review.**

## 1. Conventions

| Symbol | Meaning | Frame | Units |
|---|---|---|---|
| $p$ | position of `base_link` in `odom` | world | m |
| $q$, $R = R(q)$ | attitude, scalar-last $[x,y,z,w]$; $v_{world} = Rv_{body}$ | body to world | – |
| $v$, $\omega$ | linear and angular velocity | body | m/s, rad/s |
| $\nu = [v;\omega]$ | body velocity | body | |
| $\tau = [f;m]$ | thruster force and torque about `base_link` | body | N, N m |
| $\delta\theta$ | attitude error, $q_{true} = q \otimes \mathrm{Exp}(\delta\theta)$ | body | rad |

Both frames are x forward, y left, **z up** (REP-103). Fossen's book uses z down, so its
restoring terms have the opposite sign. $`[a]_\times`$ is the matrix with $`[a]_\times b = a \times b`$,
and $u = R^T e_3$ is world "up" seen from the body.

State $x = [p, q, v, \omega]$ has 13 numbers. The error state
$\delta x = [\delta p, \delta\theta, \delta v, \delta\omega]$ has 12, because an attitude error has only
three degrees of freedom. The covariance $P$ is 12×12 and describes $\delta x$.

## 2. Kinematics

```math
\dot p = R\,v, \qquad \dot q = \tfrac12\, q \otimes [\omega; 0]
```

`process.py: _derivative`.

## 3. Equation of motion

```math
M\dot\nu + C(\nu)\nu + D(\nu)\nu + g(q) = \tau
```

`dynamics.py: Dynamics`.

**Inertia.** $M = M_{RB} + M_A$, with $M_A = -\mathrm{diag}(X_{\dot u}, \dots, N_{\dot r})$ and

```math
M_{RB} = \begin{bmatrix} mI & -m[r_g]_\times \\ m[r_g]_\times & I_b \end{bmatrix}
```

where $I_b$ is about `base_link`, not about the centre of gravity.

**Coriolis.** The body momentum is $\pi = M\nu = [a; b]$. Newton's law written in a frame that
turns at $\omega$ and moves at $v$ gives $\dot a + \omega\times a = f$ and
$\dot b + \omega\times b + v\times a = m$. So

```math
C(\nu)\nu = S(\nu)M\nu, \qquad
S(\nu) = \begin{bmatrix} [\omega]_\times & 0 \\ {}[v]_\times & [\omega]_\times \end{bmatrix}
```

This holds for any symmetric $M$, so one expression covers the rigid body and the added mass. It
does no work: $\nu^T S M\nu = v\cdot(\omega\times a) + \omega\cdot(v\times a) = 0$.

**Drag.** $D(\nu)\nu = -(d_1 + d_2|\nu|)\nu$ per axis, with Fossen's negative coefficients
$d_1, d_2$. On the left side it has the sign of $\nu$, so it opposes motion.

**Weight and buoyancy.** Weight is $-W u$ at $r_g$ and buoyancy is $+B u$ at $r_b$. Moved to the
left side:

```math
g(q) = \begin{bmatrix} (W-B)\,u \\ (W r_g - B r_b)\times u \end{bmatrix}
```

The vehicle floats, so $W - B < 0$, and holding depth needs $\tau_z = W - B < 0$: thrust
**down**. The bag note in `pid.yaml` (about −0.54 on z to hold depth) has this sign. The torque
is zero when level and turns the vehicle upright when the centre of gravity is below the centre of
buoyancy.

**Thrusters.** $\tau = 9.80665 \cdot B \cdot \mathrm{clip}(T)$, where $T$ is `/thrusts` in kgf and column $i$
of $B$ is $[d_i; r_i\times d_i]$. $B$ uses the mounted thruster heights.
[`thrusters.yaml`](../hardware/hardware/thrusters.yaml) sets the heights of thrusters 0–3 to zero to
stop the allocator from counter-pitching, so surge really applies a pitch torque of 0.0925 m times
the force.

## 4. Error dynamics

Substitute $x_{true} = x \oplus \delta x$ and keep first-order terms, with
$R(I + [\delta\theta]_\times)$ for the true rotation:

```math
\delta\dot p = -R[v]_\times\,\delta\theta + R\,\delta v, \qquad
\delta\dot\theta = -[\omega]_\times\,\delta\theta + \delta\omega
```

```math
\delta\dot\nu = -M^{-1}\frac{\partial g}{\partial\delta\theta}\,\delta\theta
 - M^{-1}\left(\frac{\partial(C\nu)}{\partial\nu} + \frac{\partial(D\nu)}{\partial\nu}\right)\delta\nu
```

**Restoring.** $\delta u = [u]_\times\delta\theta$, so

```math
\frac{\partial g}{\partial\delta\theta} = \begin{bmatrix}(W-B)[u]_\times \\ {}[W r_g - B r_b]_\times [u]_\times\end{bmatrix}
```

**Coriolis.** $S(\nu)M\delta\nu + S(\delta\nu)M\nu$, and

```math
S(\delta\nu)\pi = \begin{bmatrix} 0 & -[a]_\times \\ -[a]_\times & -[b]_\times\end{bmatrix}\delta\nu
```

**Drag.** $\partial(\nu|\nu|)/\partial\nu = 2|\nu|$, which is continuous, so $\nu = 0$ is not special.

`dynamics.py: jacobians`, `process.py: error_jacobian`.

## 5. Discretization

Write Sections 2 and 3 as $\dot x = f(x, \tau)$ and Section 4 as $\delta\dot x = F\delta x$, with

```math
F = \begin{bmatrix} 0 & -R[v]_\times & R & 0 \\ 0 & -[\omega]_\times & 0 & I \\ 0 & \partial\dot\nu/\partial\delta\theta & \partial\dot\nu/\partial v & \partial\dot\nu/\partial\omega \end{bmatrix}
```

The bottom row is the $\delta\dot\nu$ equation of Section 4 split by column. One prediction step is

```math
x \leftarrow \mathrm{RK4}(f, x, \tau, \Delta t), \qquad P \leftarrow \Phi P\Phi^T + Q_d
```

```math
\Phi = I + F\,\Delta t, \qquad Q_d = \mathrm{diag}(0,\,q_\theta,\,q_a,\,q_\alpha)\,\Delta t
```

with $F$ taken at the state before the step, and steps of at most 0.02 s. $\Phi$ is wrong by about $(F\Delta t)^2/2$. $Q_d$ leaves out the
correlation between velocity and position noise inside one step; $\Phi$ carries it across steps.

$q_a$ and $q_\alpha$ stand for forces the model misses. An acceleration error of size $s$ that lasts
$T$ seconds acts like white noise of density $2s^2T$. They are large on purpose. The coupling between
surge and pitch in $M^{-1}$ lets a wrong pitch model push the velocity estimate, and a wrong thrust can
outweigh a healthy DVL: with $q_a = 0.04$, $q_\alpha = 0.05$ and thrust that is commanded but not
delivered, a simulated filter drifted 49 m in 30 s. With 0.2 and 5 it drifts under 0.5 m. $q_\theta$ stands for
gyro bias, which is not estimated; it lets the IMU attitude correct it within a few seconds.

## 6. Update

For a reading $z$ with noise covariance $\mathcal R$, innovation $y$ (reading minus prediction) and
$H = \partial(\text{prediction})/\partial\delta x$:

```math
S = HPH^T + \mathcal R,\quad K = PH^TS^{-1},\quad \delta x = Ky,\quad x \leftarrow x\oplus\delta x
```

```math
P \leftarrow G\left[(I-KH)P(I-KH)^T + K\mathcal RK^T\right]G^T
```

The bracket is the Joseph form, which stays positive definite under rounding. $G$ is the identity
except $G_{\theta\theta} = I - \tfrac12[\delta\theta]_\times$: after the correction, the attitude error is
measured from a slightly different attitude.

A reading is rejected when $y^TS^{-1}y > 25$, the same 5-sigma limit as `ekf.yaml`. If a
sensor has been rejected for 0.5 s, its readings are used without the check until one passes it, so a wrong
estimate cannot lock out a right sensor.

**Late readings.** A reading up to 0.1 s late describes where the vehicle was, not where it is. The
state is stepped back to the reading's time with the same process model, $y$ and $H$ are computed there, and
the correction is applied to the current state. This ignores how the error changes over the delay, at most
$F \cdot 0.1$ s. Older readings are dropped.

`ekf.py`, `estimator.py: measure`.

## 7. Sensors

| Sensor | Prediction | Nonzero blocks of $H$ |
|---|---|---|
| Depth, port at $r$ | $[p + Rr]_z$ | $\delta p$: $e_3^T$; $\delta\theta$: $-e_3^TR[r]_\times$ |
| DVL at $r$ | $v + \omega\times r$ | $\delta v$: $I$; $\delta\omega$: $-[r]_\times$ |
| Gyro | $\omega$ | $\delta\omega$: $I$ |
| IMU attitude | $q$, with $y = \mathrm{Log}(q^{-1}\otimes z)$ | $\delta\theta$: $I$ |

For the IMU attitude $H = I$ is exact at $y = 0$; away from it the value is $I - \tfrac12[y]_\times + \dots$
Its noise is given about world axes (tight tilt, loose heading) and is turned into the body frame,
$\mathcal R = R^T\mathrm{diag}(\sigma^2)R$.

## 8. Control laws

Implemented and tested offline in `control.py`. **Not connected to the vehicle.** The desired
motion $p_d, v_d, a_d, \omega_d, \alpha_d$ is in the **world** frame; $\tau$ is in the **body** frame.

**Tier 1, feedforward** added to the PID: put the desired motion through the equation of motion.
A world vector seen from the turning body also changes because the body turns:

```math
v_r = R^Tv_d,\quad \dot v_r = R^Ta_d - \omega\times v_r,\quad
\omega_r = R^T\omega_d,\quad \dot\omega_r = R^T\alpha_d - \omega\times\omega_r
```

```math
\tau_{ff} = M\dot\nu_r + C(\nu_r)\nu_r + D(\nu_r)\nu_r + g(q)
```

At rest and level this is the constant $W - B$ on z, which is what `force_feedforward` does today.

**Tier 2, inverse dynamics**, which replaces the PID:

```math
a = a_d + K_d(v_d - Rv) + K_p(p_d - p)\ \text{(world)},\qquad
\dot v = R^Ta - \omega\times v
```

```math
\dot\omega = \dot\omega_r + K_d'(\omega_r - \omega) + K_p'\,\mathrm{Log}(q^{-1}\otimes q_d)\ \text{(body)}
```

```math
\tau = M\dot\nu + C(\nu)\nu + D(\nu)\nu + g(q)
```

If the model is right, each position error follows $\ddot e + K_d\dot e + K_pe = 0$. Choose a
bandwidth and a damping ratio: $K_p = \omega_n^2$, $K_d = 2\zeta\omega_n$.

## 9. Fitting the coefficients

The equation of motion is linear in 22 numbers: added mass (6), linear and quadratic drag (12), net
weight (1) and $W r_g - B r_b$ (3). $r_g$ and $r_b$ cannot be told apart from motion alone; only
the combination matters. Integrating over a window avoids differentiating the noisy DVL:

```math
\int\tau\,dt = M\,\Delta\nu + \int\left(S(\nu)M\nu + D(\nu)\nu + g(q)\right)dt
```

One row per axis and window gives a least-squares problem. $M_{RB}$ is assumed known. Noise in $\nu$
also appears in the regressors, which biases the result slightly; longer windows reduce it. A DVL delay biases it
strongly: in simulation, an unknown 0.1 s moved surge added mass from -2.4 to 0 and gave linear drag the wrong sign.
The misfit is smallest at the true delay (1.3 N against 7.4 N), so an unknown delay can be scanned for.
The DVL's position matters as much, because $\omega\times r$ is part of its reading: 0.1 m of error in its height moved
sway added mass from -24.2 to -10.9 on a simulator run.
Standard errors come from a jackknife over blocks of time.

`identify.py`.

## 10. Assumptions

- Added mass and drag are diagonal: motion on one axis causes no force on another.
- Coefficients do not depend on depth, speed regime, or distance to the wall or surface.
- The water is still. A current would look like a velocity error.
- Commanded thrust is delivered, reaches its value at once, does not change with inflow speed, and follows the PWM
  curve at 14.8 V.
- `base_link` is where the CAD says it is relative to the thrusters and the DVL.
- Process noise is white. Sensor noise is white and independent. In reality the Xsens attitude is
  already filtered and its error is correlated with the gyro's.
- Nothing measures x, y or heading absolutely. Their errors grow, heading at the IMU's own drift.
- `/imu/orientation` heading is zero at start-up, and the filter's origin is where it starts.

## 11. Checks

| Claim | Test in `src/hsr_ekf/test/` |
|---|---|
| Quaternion algebra agrees with SciPy | `test_quaternions.py` |
| Coriolis does no work; momentum is conserved | `test_dynamics.py` |
| Restoring force and torque have the right signs | `test_dynamics.py` |
| Analytic Jacobians match finite differences | `test_dynamics.py`, `test_process.py`, `test_measurements.py` |
| RK4 beats Euler over a 60 s turn | `test_process.py` |
| $P$ stays symmetric and positive definite for 10,000 steps | `test_ekf.py` |
| The filter's error matches the $P$ it reports (NEES) | `test_ekf.py` |
| A late attitude reading is compared with the attitude it measured | `test_estimator.py` |
| DVL reads a sideways velocity when yawing in place | `test_measurements.py` |
| Known coefficients are recovered from synthetic motion | `test_identify.py` |
| A wrong centre of gravity, unit or missing thrust does not overrule the DVL | `test_estimator.py` |
| Step response matches the chosen bandwidth and damping | `test_control.py` |
| 20 % wrong coefficients do not destabilise it | `test_control.py` |
