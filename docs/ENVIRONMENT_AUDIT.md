# Environment audit

Audited 2026-12-16 on the existing host. No packages were reinstalled.

| Component | Detected | Status |
|---|---|---|
| OS | Ubuntu 24.04.5 LTS (Noble), x86_64 | Ready |
| ROS 2 | Jazzy (`/opt/ros/jazzy`) | Ready |
| Gazebo | Gazebo Sim 8.15.0 (Harmonic) | Ready |
| `ros_gz` / bridge / sim | 1.0.25 packages | Ready |
| `diff_drive_controller` | 4.43.1 | Installed |
| `controller_manager` | Not installed | Blocks ros2_control runtime |
| `gz_ros2_control` | Not installed | Blocks Gazebo ros2_control runtime |
| Python | 3.12.3 | Ready |
| PyTorch | 2.2.2+cpu | CPU available; CUDA unavailable |
| NumPy / SciPy / Matplotlib | Present | Ready |
| Pandas | Not importable | Needed in later data stage |
| FastAPI / Streamlit / Plotly | Not importable | Needed in dashboard stage |

The apt cache has candidates for the missing controller packages, but installation was attempted and blocked because this session has no root privileges (`dpkg` lock permission denied). The project includes the `ros2_control` description and controller config; its runnable first-stage backend uses Gazebo Sim's installed DiffDrive system with explicit velocity and acceleration limits.

The working tree at `/home/dhanush/Desktop/iot` was empty apart from editor metadata. The requested `/home/dhanush/odometry_research` path did not exist and was created for this project.
