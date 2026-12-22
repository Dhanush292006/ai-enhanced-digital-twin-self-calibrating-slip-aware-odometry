# Stage 2 validation

Executed 2026-12-17 on the audited ROS 2 Jazzy / Gazebo Sim host.

`colcon build --symlink-install` completed for `research_robot`, `research_estimation`, and `research_bringup`. The launch started encoder odometry, fixed-parameter encoder/IMU fusion, and the independent Digital Twin. A 0.2 m/s command was published for 30 samples at 10 Hz.

All three topics published valid `nav_msgs/Odometry` messages:

| Topic | Final x (m) | Final y (m) |
|---|---:|---:|
| `/odom/encoder` | 0.675341488 | 0.000000000 |
| `/odom/fused` | 0.675341350 | 0.000427178 |
| `/odom/digital_twin` | 0.675341351 | 0.000423994 |

The positions closely matched on this normal-floor straight run. This is a smoke validation, not a comparative accuracy result: slip was not present in this run, and RMSE, ATE, RPE, and latency evaluation are still pending. Ground truth was not subscribed by any estimator. `/ground_truth/tf` remains isolated for future evaluation tooling.

The fused node uses IMU yaw-rate plus encoder yaw-rate; the Digital Twin has separate state/parameter tracking and publishes a wheel/IMU residual and confidence. The current calibration topic reports the initial parameter values with a confidence indicator; it does not yet adapt wheel radii or separation.
