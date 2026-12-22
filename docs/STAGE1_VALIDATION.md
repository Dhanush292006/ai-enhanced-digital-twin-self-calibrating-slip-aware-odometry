# Stage 1 validation

Executed 2026-12-16 on Ubuntu 24.04.5, ROS 2 Jazzy, Gazebo Sim 8.15.0.

## Build and model checks

- `colcon build --symlink-install`: both `research_robot` and `research_bringup` built successfully.
- Xacro generated URDF and Gazebo accepted its SDF conversion.
- `gz sdf -k` accepted all four worlds: research lab, medium friction, low friction, and asymmetric friction.
- ROS launch spawned the robot successfully. A bounded `/cmd_vel` input moved it forward.
- `/joint_states`, `/ground_truth/tf`, `/imu/data`, `/camera/image`, and Gazebo wheel odometry bridges appeared. IMU messages arrived; camera frames were 640 px wide.
- The acceleration-limited command bridge was observed increasing wheel speed from zero to about 7.8 rad/s over 1.5 s, then reaching 12 rad/s for a 0.6 m/s request. It ramps down on stop/timeout.

## Measured wheel-ground slip

The probe used finite differences of independent Gazebo model poses for chassis linear/angular speed and Gazebo joint states for wheel angular speed. Contact velocities include yaw-rate contribution at each wheel center. Both runs used `--speed 0.6 --duration 5`.

| Surface | Acceleration mean slip ratio (L/R) | Acceleration peak (L/R) | Steady mean (L/R) | Ground-truth total distance |
|---|---:|---:|---:|---:|
| Normal, `mu=10` | 0.0195 / 0.0195 | 0.1386 / 0.1386 | 0.0000 / 0.0000 | 2.9772 m |
| Low, `mu=0.02` | 0.4765 / 0.4765 | 0.5767 / 0.5767 | 0.0377 / 0.0377 | 2.9348 m |

These measurements confirm the floor friction setting changes actual wheel-ground relative motion. Transient slip is much larger during acceleration on the low-friction surface. The saved recordings and plot are in `data/validation/`.

## Not validated yet

A split-friction floor and independent left/right wheel friction arguments parse and launch, but measured left/right slip difference remained negligible. I have kept those recordings as exploratory and do not count asymmetric slip as successful. The Gazebo native drive backend uses acceleration-limited velocity targets, not torque-based actuation. The project includes a `ros2_control` backend and wheel effort limits, but cannot exercise that path because `controller_manager` and `gz_ros2_control` are absent from this host and package installation needs root access.
