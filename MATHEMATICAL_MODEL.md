# Mathematical model

## Differential-drive motion

For wheel radii rL and rR, wheel separation b, and angular rates wL and wR:

~~~
vL = rL * wL
vR = rR * wR
v  = (vL + vR) / 2
w  = (vR - vL) / b
~~~

The encoder and baseline fusion nodes integrate a midpoint unicycle model:

~~~
theta[k+1] = wrap(theta[k] + w * dt)
x[k+1]     = x[k] + v * cos(theta[k] + w*dt/2) * dt
y[k+1]     = y[k] + v * sin(theta[k] + w*dt/2) * dt
~~~

Encoder-only odometry uses wheel rates only. The fixed-parameter fused baseline uses a scalar Kalman update for yaw rate: encoder yaw rate is the prior and IMU z angular velocity is the observation. This is not a full inertial EKF.

## Error-state encoder/IMU EKF

The separate /odom/ekf node estimates state [x, y, theta, b_g], where b_g is z-axis gyro bias. Wheel-derived forward speed drives planar translation; bias-corrected IMU yaw rate predicts heading. Encoder yaw increments provide a heading measurement.

The yaw innovation and adaptive encoder measurement variance are:

~~~
r = wrap((theta[k] + omega_enc * dt) - theta_pred)
R_enc = (sigma_enc^2 + k_slip * (r / dt)^2) * dt^2
~~~

A large innovation increases R_enc, reducing encoder influence. The gyro-bias update is gated when |r/dt| exceeds 0.02 rad/s so persistent wheel/IMU disagreement is not learned as gyro bias. The EKF publishes pose covariance and does not consume ground truth. This is a planar kinematic EKF: it does not estimate wheel radii/separation, use accelerometer integration, or correct forward slip.

## Digital Twin

The Twin keeps its own pose and nominal wheel parameters and integrates wheel-derived forward speed. It adjusts yaw rate using a residual-dependent scalar Kalman update with IMU angular velocity. It publishes Twin odometry, wheel/IMU residual telemetry, and current parameter telemetry. The parameter output currently reports initial values; online calibration is not implemented.

## Ground-truth-derived wheel slip

Wheel tread speeds are sL = rL*wL and sR = rR*wR. From ground-truth chassis forward velocity v and yaw rate w, wheel-center ground speeds are:

~~~
uL = v - (b/2) * w
uR = v + (b/2) * w
~~~

The bounded symmetric slip labels recorded for ML preparation are:

~~~
slip_i = (s_i - u_i) / max(abs(s_i) + abs(u_i), slip_floor)
~~~

The sum denominator bounds the label to [-1, 1]. Existing raw *_slip_ratio_symmetric columns were written with a max denominator and are not valid bounded labels; the raw files remain immutable, while scripts/ml/prepare_dataset.py creates corrected labels in data/processed/. A legacy tread-normalized label is also retained for comparison with the Stage 1 probe. It divides by max(abs(s_i), epsilon) and can exceed one when the wheel slows while the chassis coasts.

These labels are derived from independent Gazebo pose differences and nominal wheel geometry. Direct wheel-contact velocity is not separately sensed, so the label depends on accurate simulation geometry and pose timing.

## GRU baseline

The offline PyTorch model consumes 16 time-varying features: wheel rates, IMU acceleration/angular rate, commanded velocities, Twin wheel-speed predictions, Twin yaw-rate residual, and confidence. It uses a 50-sample input sequence, stacked GRU hidden sizes 64 and 32, and four outputs: left/right symmetric slip and left/right tread-to-ground motion residuals. Features are normalized from training experiments only. Whole experiment IDs are split before windows are formed.

The first trained model performed worse than a zero-slip baseline on its held-out normal-friction figure-eight. It is not a validated slip estimator and is not connected to robot control.

## Constrained wheel-geometry calibration core

When metric visual body-forward speed is reliable, wheel radii can be estimated from `v_vis = 0.5 * wl * rL + 0.5 * wr * rR`. With the radii estimate and an independently bias-corrected IMU yaw rate, inverse separation follows from `gyro_z - bias = (rR * wr - rL * wl) / b`. `adaptive_calibration_core.py` applies separate constrained RLS updates to the radius vector and inverse separation. It rejects observations unless the decision manager permits calibration, slip is not suspected, visual/IMU quality gates pass, and recent wheel motion contains observable straight and turn excitation.

The core has synthetic convergence tests only. Since moving RGB-D odometry is not validated, it is not connected to a live calibration node and does not alter Digital Twin parameters.

## Evaluation metrics

The evaluator reports raw world-frame position RMSE and start-aligned ATE after applying one rigid SE(2) transform from the first paired pose. It also reports orientation RMSE and fixed-horizon RPE; the default RPE horizon is one second. Slip summaries can exclude wheel rates below a configurable threshold.

## Current limitations

Moving camera visual odometry remains unvalidated; calibrated ML uncertainty, slip compensation, live adaptive wheel updates, and confidence-aware final odometry are not implemented. A constrained calibration math core exists but has only synthetic validation.
