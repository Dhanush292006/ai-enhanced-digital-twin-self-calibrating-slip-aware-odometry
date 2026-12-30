# AI-enabled multi-sensor odometry research

This ROS 2 Jazzy and Gazebo Harmonic workspace contains a configurable differential-drive rover, sensor bridges, a procedural alpine mountain world, an autonomous mapped route, a feedback speed controller, encoder odometry, scalar encoder/IMU fusion, a four-state EKF, a mathematical Digital Twin, experiment recording/evaluation, experimental RGB-D visual odometry, motion profiles, and an initial PyTorch GRU pipeline.

## Build and launch

~~~
source /opt/ros/jazzy/setup.bash
cd ~/Desktop/iot/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch research_bringup sim.launch.py \
  world:=mountain_terrain.sdf headless:=false dashboard:=true \
  left_friction:=1.0 right_friction:=1.0 \
  left_slip:=0.02 right_slip:=0.02
~~~

After building, `bash ~/Desktop/iot/scripts/open_terrain_demo.sh` opens the rocky alpine course and dashboard. The course is a locally generated 120 m x 120 m terrain mesh sampled every 0.25 m, with a level launch plateau, gravel ascent, rocky pass, side slopes, downhill valley, and five physical speed breakers. Its 25 visible terrain tiles use the same metre-valued mesh for rendering and collision, with geology-specific friction. The additional `rainy_road.sdf` world has a single uninterrupted 58 m asphalt mesh beneath five wet-grip collision zones, visible Gazebo rain, reflective pavement, and standing water along the same autonomous route. The smooth comparison surface remains available as `smooth_terrain.sdf`.

Launch the rainy road with `bash ~/Desktop/iot/scripts/open_rainy_road.sh`, or run `ros2 launch research_bringup rainy_road.launch.py` from `ros2_ws` after sourcing ROS and the workspace. The Gazebo startup camera opens close to the rover at the road start. The shared `sim.launch.py` accepts `world:=...` when you want another world.

For the rainy mountain forest, run `python3 scripts/generate_wet_mountain_forest.py` and rebuild, then use `bash scripts/open_mountain_forest.sh` or `ros2 launch research_bringup mountain_forest.launch.py`. This separate 120 m x 120 m 3D world has an approximately 80 m winding muddy trail ending near x=58 m, 360 collidable pines, rocks, shrubs, three low-grip puddle meshes, rain particles and fog. Its road collision meshes use separate dry gravel, wet gravel, mud, wet rock and water friction values. See [docs/WET_MOUNTAIN_FOREST.md](docs/WET_MOUNTAIN_FOREST.md) for exact commands, topic list, physics parameters and limitations.

The terrain is original procedural geometry inspired by the rocky alpine appearance of Gardetta Pass and Campo Imperatore; it is not a surveyed DEM or a copy of either location. Run `python3 scripts/generate_mountain_terrain.py` to regenerate the 25 terrain OBJ meshes, continuous geology texture, and preview. Rock outcrops are part of the terrain mesh, so the visible surface and collision surface stay aligned. The dashboard streams the front camera and 360-degree LiDAR scan, displays the route map and twin trajectories, and provides manual and autonomous controls. Its autonomous speed controller slows for nearby obstacles, breakers, steep tilt, rough scree, and twin slip/divergence signals. The adjustable rover speed cap is 0.05–0.35 m/s; the 100 km/h posted route value is for display and does not change the rover model’s physical speed. The rover is the original differential-drive model with its two driven wheels, center caster, dimensions, and IMU/camera arrangement preserved. The dashboard's wheel-to-body speed difference is a slip proxy; actual tire contact-speed or ground-truth validation is still required.

See USER_GUIDE.md, EXPERIMENT_GUIDE.md, docs/STAGE3_VALIDATION.md, docs/STAGE5_EKF_VALIDATION.md, docs/STAGE6_VISUAL_ODOMETRY.md, and docs/STAGE8_ADAPTIVE_CALIBRATION.md for recording and analysis.

## Measured simulation results

A fresh low-friction straight run recorded 752 samples over 15.02 seconds and 2.376 m of ground-truth travel. Its start-aligned ATE was 0.2605 m for encoder odometry, 0.2606 m for encoder/IMU fusion, and 0.2605 m for the Digital Twin.

A normal-friction figure-eight recorded 1,251 samples over 25 seconds. The measured start-aligned ATE was 0.1916 m encoder-only, 0.0197 m fused, and 0.0062 m for the Twin. These are single-run results, not statistical evidence.

A 60-second normal-friction circle run recorded the new EKF and all other estimators. The EKF had 0.0433 m start-aligned ATE and 6.41° orientation RMSE; scalar fusion and the Twin were lower in this single run. See docs/STAGE5_EKF_VALIDATION.md.

The rule-based calibration decision manager publishes confidence, slip suspicion, observation rejection, and update-eligibility topics; it does not change wheel parameters or correct odometry. Its decisions were recorded live in ID 20261217T162819Z_a4da466f. See docs/STAGE7_DECISION_MANAGER.md.

The offline GRU uses processed datasets with corrected bounded slip labels. On the held-out figure-eight, slip MAE was worse than a zero-slip baseline for both wheels, with many false positives and missed right-wheel slip. The checkpoint is not suitable for control. Raw recordings remain unchanged. Details and real-data plots are in docs/STAGE4_GRU_VALIDATION.md and data/evaluation/.

## Current scope and limitations

Current ROS outputs are /odom/encoder, /odom/fused, /odom/ekf, /odom/visual (experimental), and /odom/digital_twin; the rule-based manager publishes /calibration/confidence and /calibration/decision. Ground truth is isolated from online estimators. The training/inference pipeline is offline and does not publish /slip_prediction or corrected odometry.

Moving RGB-D visual odometry remains unvalidated: its only moving run predates the timestamp-buffer fix and performed poorly. A stationary post-fix run had no robot travel and is not accuracy evidence. The constrained adaptive-calibration RLS math core is implemented and passes synthetic checks, but it is not connected to ROS because it depends on trustworthy metric visual odometry. A useful/generalizing slip model, uncertainty estimation, slip compensation, online wheel calibration, /odom/ml_corrected, /odom/final, RF/XGBoost benchmarks, a full experiment analysis dashboard, and final scientific validation remain open. The local live dashboard is for teleoperation and telemetry; it does not claim estimator accuracy. This host lacks controller_manager, gz_ros2_control, scikit-learn, and xgboost; PyTorch is CPU-only. The default motor model ramps velocity targets and is not torque controlled.
