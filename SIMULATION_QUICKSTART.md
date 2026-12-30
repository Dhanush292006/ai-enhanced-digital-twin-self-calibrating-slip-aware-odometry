# Complete rover simulation quick start

This package contains the ROS 2 Jazzy and Gazebo Harmonic differential-drive research rover, locally generated alpine mountain terrain, LiDAR, autonomous route follower, feedback speed controller, odometry estimators, digital twin, and live dashboard.

## Build and launch

Open a terminal in the project folder and run:

```bash
cd ~/Desktop/iot/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch research_bringup sim.launch.py \
  world:=mountain_terrain.sdf \
  headless:=false dashboard:=true dashboard_port:=8080 \
  speed_limit_kmh:=100 \
  left_friction:=1.0 right_friction:=1.0 \
  left_slip:=0.02 right_slip:=0.02
```

Open **http://127.0.0.1:8080** on the same computer. Press **START AUTONOMOUS PATH** to follow the mapped ghat route or use the dashboard’s held manual drive buttons. Press **STOP** to halt.

## What is included

- A locally generated 120 m by 120 m, 0.25 m sampled mountain mesh with 23 m of relief. Visible terrain and collision use the same mesh.
- Grassy hills, gravel trail, loose scree, rocky shoulders, geological friction regions, a level start pad, and five raised speed breakers.
- The existing differential-drive rover, front camera, IMU, and 540-beam 360-degree LiDAR.
- Autonomous waypoint following with lidar obstacle checks, tilt/scree/breaker speed reductions, and closed-loop speed control.
- Encoder, fused, EKF, visual, and digital-twin odometry streams with route and trajectory displays in the dashboard.
- Experiment data, models, analysis scripts, and research documentation.

The dashboard speed cap is adjustable from 0.05 to 0.35 m/s. The 100 km/h value is a posted route limit for display; it does not change the rover model’s physical speed.

## Switch to the rainy road

Stop the current launch with **Ctrl+C**, then run this from `ros2_ws` after sourcing ROS and the workspace:

```bash
ros2 launch research_bringup rainy_road.launch.py
```

This world follows the same mapped curve on one uninterrupted 58 m asphalt mesh. Five overlapping collision zones keep wheel contact continuous while applying distinct wet-grip friction values, including a standing-water patch. The visible rain comes from Gazebo’s particle emitters. Gazebo opens close to the stationary rover at the road start; use **START AUTONOMOUS PATH** in the dashboard to drive.

## Switch to the muddy mountain forest

From the project root, generate the separate terrain, trail and forest assets once:

```bash
python3 scripts/generate_wet_mountain_forest.py
cd ros2_ws
colcon build --symlink-install --packages-up-to research_bringup
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch research_bringup mountain_forest.launch.py
```

The forest launch keeps the world overview camera, starts the same research rover and dashboard, and applies friction on the actual trail collision mesh. The 120 m terrain has 360 pines, 110 collidable rocks, 210 small shrubs, three water patches, rain particles, fog, and a roughly 80 m winding trail path whose x coordinate ends at 58 m. Surface coefficients are dry gravel 0.75, wet gravel 0.40, mud 0.25, wet rock 0.20, and water 0.15. For regeneration details and the direct Gazebo command, see [docs/WET_MOUNTAIN_FOREST.md](docs/WET_MOUNTAIN_FOREST.md).

For terrain generation and experiment instructions, see [USER_GUIDE.md](USER_GUIDE.md) and [EXPERIMENT_GUIDE.md](EXPERIMENT_GUIDE.md).
