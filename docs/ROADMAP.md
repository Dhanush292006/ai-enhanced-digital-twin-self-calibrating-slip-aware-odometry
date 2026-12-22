# Staged development status

## Stage 1 — robot and simulation

Implemented: configurable Xacro geometry/inertias, two drive wheels and caster, IMU/camera, Gazebo WheelSlip and DiffDrive systems, friction worlds, bridges, acceleration-limited motor targets, and pose-based slip probe.

Verified: all three ROS packages build; worlds parse; robot spawns and moves; sensor messages publish; measured slip differs between low and normal friction. Split-friction experiments remain exploratory. The installed fallback is not torque control.

## Stage 2 — odometry and Digital Twin

Implemented: encoder-only /odom/encoder, scalar encoder/IMU yaw-rate fusion /odom/fused, four-state pose/gyro-bias EKF /odom/ekf, and separate sensor-driven /odom/digital_twin with residual/confidence and initial parameter telemetry.

Verified: all four odometry outputs publish in live simulation. Deterministic EKF checks and a recorded normal-friction circle passed; the EKF underperformed scalar fusion and the Twin on that single run. Estimator nodes do not subscribe to ground truth. Scalar fusion is not a full EKF, and the Twin does not adapt parameters.

## Stage 3 — recording and evaluation

Implemented: experiment CSV/JSON recorder, timestamp matching, GT-derived wheel-slip labels, corrected bounded labels in immutable-raw-derived processed datasets, ATE/world-frame error, orientation RMSE, fixed-horizon RPE, metric JSON, trajectory/error and slip plots, and straight/circle/figure-eight command profiles.

Verified: fresh low-friction straight, normal-friction straight, and normal-friction figure-eight runs produced recorded trajectories and metrics. See docs/STAGE3_VALIDATION.md.

## Stage 4 — initial GRU pipeline

Implemented: 16 sensor/command/Twin features, 50-sample 64/32-unit PyTorch GRU, experiment-level train/validation/test separation, train-only normalization, CPU training, checkpointing, prediction-only inference, regression/classification metrics, zero-slip baseline, and training/test plots.

Verified: a two-run training job and held-out figure-eight test completed. The GRU had worse slip MAE than the zero-slip baseline on this small test and many false positives. Treat it as a failed initial generalization check, not a working slip estimator. The rule-based calibration decision manager is implemented and tested, but does not yet update parameters or compensate odometry. See docs/STAGE4_GRU_VALIDATION.md and docs/STAGE7_DECISION_MANAGER.md.

## Remaining stages

5. Gather repeated and diverse trajectories/conditions; improve GRU, add calibrated uncertainty, Random Forest and XGBoost benchmarks.
6. RGB-D visual odometry has been implemented experimentally. Its deterministic math checks pass, but its moving run predates the RGB/depth pairing fix and performed poorly. A post-fix stationary run has zero travel and cannot validate accuracy. Repeat a moving run, then continue full multi-sensor inertial fusion.
7. A constrained dual-regression RLS math core now estimates wheel radii and separation from metric visual motion and bias-corrected IMU yaw. It passes synthetic gating/observability/convergence checks, but is not a ROS node and is not connected because moving visual odometry remains unvalidated. Integrate it only after that input is validated.
8. /odom/ml_corrected and /odom/final with uncertainty-aware fusion.
9. Expanded experiment manager and analysis dashboard, exports, ablations, and broader validation. A local ROS telemetry/teleoperation dashboard is now available for live mountain-versus-smooth runs.

The host lacks controller_manager, gz_ros2_control, scikit-learn, and xgboost; CUDA is also unavailable. No final-method performance improvement is claimed.
