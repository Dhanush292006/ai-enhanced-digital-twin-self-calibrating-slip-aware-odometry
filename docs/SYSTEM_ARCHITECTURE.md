# System architecture

~~~mermaid
flowchart LR
  G[Gazebo robot and friction world] -->|joint states, IMU, image| B[ros_gz_bridge]
  G -->|model poses for evaluation| B
  U[/cmd_vel] --> M[Acceleration-limited motor node]
  M -->|/cmd_vel_gz| B
  B --> J[/joint_states]
  B --> I[/imu/data]
  B --> C[/camera/image and camera_info]
  B --> T[/ground_truth/tf — evaluation only]
  J --> E[Encoder odometry]
  J --> F[Scalar encoder/IMU yaw fusion]
  I --> F
  J --> K[Four-state pose and gyro-bias EKF]
  I --> K
  J --> D[Digital Twin]
  I --> D
  E --> OE[/odom/encoder]
  F --> OF[/odom/fused]
  K --> OK[/odom/ekf]
  D --> OD[/odom/digital_twin]
  D --> R[/twin/prediction_residual]
  A --> AC[/calibration/confidence]
  A --> AD[/calibration/decision and status]
  J --> L[Trajectory recorder]
  I --> L
  C --> L
  T --> L
  OE --> L
  OF --> L
  OK --> L
  OD --> L
  R --> L
  AC --> L
  AD --> L
  L --> CSV[Experiment CSV and metadata]
  CSV --> X[Offline evaluator and plots]
  CSV --> P[Trajectory-level split and train-only normalization]
  P --> GRU[Offline PyTorch GRU]
  CSV --> GT[Offline test labels only]
  GRU --> PR[Prediction-only CSV]
  PR --> GT
~~~

Gazebo physical state, encoder odometry, scalar fusion, the error-state EKF, and the mathematical Twin are separate state sources. Online estimator nodes do not subscribe to /ground_truth/tf. The trajectory recorder uses ground truth to derive labels; the offline evaluator and held-out scoring use it for metrics.

The EKF estimates planar pose and z-axis gyro bias from wheel motion and IMU yaw rate. It adapts encoder-yaw measurement variance to disagreement and gates bias updates during large residuals. It does not estimate wheel parameters or correct forward wheel slip.

The decision manager consumes measured wheel/IMU data, command excitation, Twin residuals/confidence, and EKF innovation. It publishes slip suspicion, sensor reliability, observation rejection, calibration eligibility, and confidence. It does not update wheel parameters or apply compensation; persistent mismatch remains a hypothesis requiring an independent motion reference.

The offline GRU receives wheel, IMU, command, and Twin features only. Its inference path constructs windows without reading ground-truth fields. The current model is not a ROS node and does not publish corrected odometry.

The simulation uses Gazebo Harmonic and ros_gz. Because controller_manager and gz_ros2_control are absent on the audited host, the motor model ramps velocity targets and is not torque-controlled actuation.

The verified workspace includes four odometry topics, a mathematical Twin, a synchronized recorder, offline evaluation, and a first GRU training/inference pipeline. The GRU failed the initial zero-baseline check, and the single EKF circle evaluation did not outperform scalar fusion or the Twin. Adaptive wheel calibration, visual odometry, corrected final odometry, automated experiments, and dashboard remain future stages.
