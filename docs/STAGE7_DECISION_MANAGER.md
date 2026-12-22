# Stage 7 validation: rule-based calibration decision manager

## Decision rules

The ROS 2 calibration_decision_manager consumes wheel rates, IMU covariance, commanded motion, Digital Twin residual/confidence, and EKF yaw innovation. It does not subscribe to ground truth. It publishes /calibration/confidence (Float64), /calibration/decision (eight numeric flags), and /calibration/status (JSON).

The decision vector order is:

1. slip_suspected
2. compensation_requested
3. sensor_reliable
4. calibration_update_allowed
5. observation_rejected
6. sufficient_excitation
7. residual_stable
8. persistent_model_mismatch_suspected

Slip is suspected if Twin yaw residual or EKF yaw innovation exceeds 0.12 rad/s, or Twin confidence falls below 0.35. A residual is stable after 25 decision samples with standard deviation below 0.03 rad/s. Calibration eligibility also requires fresh, reliable measurements and both straight-motion and turning excitation in the recent command window. A stable moderate residual between 0.05 and 0.12 rad/s is flagged as a persistent mismatch cue. This cannot distinguish wheel-parameter error from sustained slip without an independent motion reference.

The manager only gates and describes observations. compensation_requested is a decision output; no slip-compensation controller consumes it yet. calibration_update_allowed is an eligibility flag; there is no wheel-parameter estimator or update in this stage.

## Verification

- Deterministic core checks passed for stable update eligibility, transient-slip rejection, persistent-mismatch cue, stale sensor/command handling, insufficient excitation, confidence bounds, and valid startup JSON.
- The ROS 2 workspace built successfully with the manager installed as a launch node.
- Live topics were observed in Gazebo. At rest, the manager reported reliable sensors but rejected calibration because there was no fresh command or sufficient excitation.
- A 60-second normal-friction run, 20261217T162819Z_a4da466f, recorded 3,000 ground-truth-aligned rows while applying a five-second straight segment followed by a five-second circle. Ground truth was used only by the recorder and evaluator.
- The recorder captured EKF diagnostic fields in 2,992 rows and manager decision/status fields in 1,199 rows. Of those manager rows, 88 had sufficient excitation and calibration_update_allowed=true. No row in this normal-friction experiment flagged slip. This shows the gate operated; it does not demonstrate parameter convergence.

Metrics and plots for all odometry outputs are in data/evaluation/20261217T162819Z_a4da466f_metrics.json and the matching PNG files. This telemetry-development run is not a separate performance claim.

## Remaining work

An independent metric motion reference, online integration of the constrained RLS/least-squares wheel-radius and wheel-separation core, parameter history, actual slip compensation, and corrected /odom/ml_corrected and /odom/final remain unimplemented. RGB-D visual odometry now exists experimentally, but has not passed moving validation and therefore cannot yet separate a steady parameter mismatch from steady slip.
