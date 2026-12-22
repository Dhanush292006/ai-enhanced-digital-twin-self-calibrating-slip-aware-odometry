# Stage 5 validation: encoder/IMU EKF baseline

## Implementation

The new ROS 2 node publishes /odom/ekf and estimates planar x, y, yaw, and z-axis gyro bias. Wheel-derived forward speed drives translation. Bias-corrected IMU yaw rate predicts heading, while wheel-derived yaw increments provide a measurement update. The encoder-yaw variance grows with the squared encoder/IMU innovation. Gyro-bias updates are gated when the absolute rate innovation exceeds 0.02 rad/s, reducing the chance that sustained wheel slip is learned as IMU bias. Pose covariance is published in nav_msgs/Odometry. The estimator does not subscribe to ground truth.

This is a kinematic planar EKF. It does not estimate wheel geometry, integrate accelerometer data, estimate camera motion, or correct forward-speed slip. /odom/fused remains the separate scalar yaw-rate fusion baseline.

## Verification

- The full colcon build completed for research_robot, research_estimation, and research_bringup after adding the node.
- Deterministic numerical checks passed for straight-line integration, gyro-bias convergence, bias-update gating under a large wheel/gyro mismatch, and positive-semidefinite covariance.
- A live /odom/ekf message was received in Gazebo with odom/base_footprint frames and populated pose/twist covariance.
- A first capture, 20261217T160701Z_5e8eb79d, recorded only 0.019 m because the motion profile began as its 20-second recorder ended. It is excluded.
- A 60-second circle run, 20261217T160856Z_6e1b9391, captured a full path but used a permissive 0.1 rad/s bias gate during tuning. It is retained as exploratory and excluded from the selected comparison.

## Selected live circle run

The selected run is 20261217T161521Z_eff6be0b in research_lab.sdf (normal friction). The recorder captured 3,001 samples over 60 simulation seconds. A 10-second circle profile traveled 2.975 m; motion was followed by a stationary recording tail. At least 520 left and 542 right moving-wheel samples contributed to the slip summary.

| Estimator | Start-aligned ATE RMSE (m) | World position RMSE (m) | 1 s translation RPE RMSE (m) | Orientation RMSE |
|---|---:|---:|---:|---:|
| Encoder | 0.27256 | 0.27256 | 0.00457 | 32.42 deg |
| Scalar encoder + IMU | 0.02818 | 0.02827 | 0.00097 | 4.01 deg |
| Four-state EKF | 0.04325 | 0.04325 | 0.00116 | 6.41 deg |
| Digital Twin | 0.01086 | 0.01095 | 0.00089 | 1.82 deg |

These are single-run results. On this circle, the EKF was better than encoder-only odometry and worse than scalar fusion and the Digital Twin. No general performance claim follows from one trajectory.

Corrected bounded-slip labels for the run had mean absolute magnitude 0.02985 left and 0.02007 right, with peaks 0.1973 and 0.4452. These labels are computed offline from ground truth and are not inputs to the EKF.

## Artifacts and limits

The raw recording is data/raw/20261217T161521Z_eff6be0b.csv with JSON metadata. Metrics and plots are in data/evaluation/20261217T161521Z_eff6be0b_metrics.json, data/evaluation/20261217T161521Z_eff6be0b_trajectories.png, and data/evaluation/20261217T161521Z_eff6be0b_slip.png.

This EKF is an additional classical baseline, not the requested corrected final odometry. RGB-D visual odometry is implemented experimentally but has not passed a moving validation after the pairing fix. Adaptive wheel updates, a functioning slip predictor, confidence-aware final fusion, and repeated condition/seed studies remain open.
