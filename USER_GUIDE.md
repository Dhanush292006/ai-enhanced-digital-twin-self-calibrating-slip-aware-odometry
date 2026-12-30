# User guide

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

Gazebo opens on the locally generated rocky alpine terrain mesh. Open **http://127.0.0.1:8080** on the same computer for the live dashboard. It displays the onboard RGB camera, 360-degree LiDAR scan, terrain map and route, IMU tilt, wheel speeds, Gazebo body speed, encoder/fused/EKF/digital-twin paths, speed-controller values, and held manual drive controls.

Click **START AUTONOMOUS PATH** to follow the mapped mountain route. The controller uses LiDAR clearance, IMU tilt, upcoming speed breakers, rough scree sections, and digital-twin slip/divergence signals to reduce speed. The PI speed controller compares the target with measured Gazebo speed and limits acceleration. Adjust the autonomous cap in the dashboard from 0.05 to 0.35 m/s. The route’s 100 km/h posted value is a display setting; the research rover remains within its model speed. Use **STOP** at any time; manual hold-to-drive buttons are available below it. This is a simple reactive research controller, not a fully validated autonomous-driving system.

After building once, start both windows with:

~~~
bash ~/Desktop/iot/scripts/open_terrain_demo.sh
~~~

For a separate level-only control run, stop the simulation and relaunch with `world:=smooth_terrain.sdf` using the same friction and slip settings:

~~~
ros2 launch research_bringup sim.launch.py \
  world:=smooth_terrain.sdf headless:=false dashboard:=true \
  left_friction:=0.35 right_friction:=0.35 \
  left_slip:=0.02 right_slip:=0.02
~~~

The mountain is locally generated terrain inspired by the rocky alpine appearance of Gardetta Pass and Campo Imperatore; it is not a surveyed DEM. Its 120 m x 120 m mesh is sampled at 0.25 m and has about 23 m of relief, regional soil/gravel/rock friction, a flat spawn plateau, an uphill gravel path, a rocky pass, and a downhill valley. The former `terrain_comparison.sdf` filename remains as an alias to the same alpine course. Use the smooth world for flat-ground comparisons. For the mountain world:

~~~
ros2 launch research_bringup sim.launch.py \
  world:=mountain_terrain.sdf headless:=false \
  left_friction:=1.0 right_friction:=1.0 \
  left_slip:=0.02 right_slip:=0.02
~~~

Drive slowly forward from the spawn pad to reach the slopes. The dashboard speed-difference display is a diagnostic proxy; use the slip probe and recorder for independent wheel-ground slip measurements. Each of the 25 terrain OBJ meshes supplies both its visible surface and its collision geometry, with geology-specific friction set on the corresponding collision tile. The shared surface texture follows the generated elevations and slopes continuously across tile boundaries.

For the rainy road, stop the current launch with **Ctrl+C** and relaunch with `world:=rainy_road.sdf`. The route has five wet-pavement friction zones and a low-grip standing-water stretch. The dashboard selects the rainy-road route preview and lowers the autonomous speed target on wet pavement. Rain particles are visual and sensor scatter; wheel traction changes come from the road collision surfaces.

For the muddy mountain forest, generate and build its assets, then launch the dedicated entry point:

~~~
cd ~/Desktop/iot
python3 scripts/generate_wet_mountain_forest.py
cd ros2_ws
colcon build --symlink-install --packages-up-to research_bringup
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch research_bringup mountain_forest.launch.py
~~~

This world has a separate 120 m x 120 m procedural mountain mesh and winding muddy trail. The trail replaces its terrain collision corridor, so dry gravel, wet gravel, mud, wet rock and three puddle patches can carry distinct Bullet friction values. The launch starts the original rover and sensors, keeps the world camera, and selects the generated forest map in the dashboard. Rain and fog are rendering effects; puddles are low-friction solid contact patches. For measured-data topics, direct Gazebo launch, mesh counts and limitations, see [docs/WET_MOUNTAIN_FOREST.md](docs/WET_MOUNTAIN_FOREST.md).

After starting the recorder in another terminal, drive up the first hill:

~~~
python3 ~/Desktop/iot/scripts/run_motion_profile.py \
  --profile straight --duration 55 --linear-speed 0.25
~~~

## Drive and inspect

Publish a five-second forward command from another sourced terminal:

~~~
source /opt/ros/jazzy/setup.bash
source ~/Desktop/iot/ros2_ws/install/setup.bash
ros2 topic pub -r 10 --times 50 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.6}}'
~~~

Available motion profiles include straight, circle, and a parametric figure-eight:

~~~
python3 ~/Desktop/iot/scripts/run_motion_profile.py \
  --profile figure_eight --duration 20 --axis-a 0.35 --axis-b 0.35
~~~

Inspect measurements with:

~~~
ros2 topic echo --once /joint_states
ros2 topic echo --once /imu/data
ros2 topic echo --once /camera/image
ros2 topic echo --once /odom/encoder
ros2 topic echo --once /odom/fused
ros2 topic echo --once /odom/ekf
ros2 topic echo --once /odom/visual
ros2 topic echo --once /visual/status
ros2 topic echo --once /odom/digital_twin
ros2 topic echo --once /twin/prediction_residual
ros2 topic echo --once /calibration/confidence
ros2 topic echo --once /calibration/decision
ros2 topic echo --once /calibration/status
~~~

/ground_truth/tf is for offline evaluation and labels. Online odometry and GRU inference do not read it.

`/odom/visual` is an experimental RGB-D output. Its math core passes synthetic checks, but it has not yet passed a moving-trajectory validation after the RGB/depth pairing fix. Check `/visual/status` for frame and PnP diagnostics; do not treat this estimate as a validated baseline.

## Record and evaluate

Start a recorder after launching the simulation and before issuing motion:

~~~
python3 ~/Desktop/iot/scripts/record_trajectory.py \
  --output-dir ~/Desktop/iot/data/raw \
  --name low_friction_straight \
  --ground-condition low_mu_0.02 \
  --duration 15
~~~

The recorder writes a unique CSV and JSON metadata file with wheel state, IMU, command inputs, camera timestamps, odometry outputs, Twin residuals, and ground-truth-derived slip labels. For existing raw files, use the preparation step below to recalculate bounded labels; legacy *_slip_ratio_symmetric columns are not used.

Evaluate a completed run:

~~~
mkdir -p ~/Desktop/iot/data/evaluation
python3 ~/Desktop/iot/scripts/evaluate_trajectories.py \
  ~/Desktop/iot/data/raw/EXPERIMENT_ID.csv \
  --rpe-horizon 1.0 --min-wheel-rate 0.2 \
  --json ~/Desktop/iot/data/evaluation/EXPERIMENT_ID_metrics.json \
  --plot ~/Desktop/iot/data/evaluation/EXPERIMENT_ID_trajectories.png \
  --slip-plot ~/Desktop/iot/data/evaluation/EXPERIMENT_ID_slip.png
~~~

Check sample coverage and ground-truth travel before including a run. The evaluator includes /odom/ekf when present; older recordings without that topic are reported as missing. The evaluator reports start-aligned ATE and raw world-frame error. Keep stationary checks and incomplete motion profiles out of motion metrics.

## Initial GRU pipeline

The current CPU GRU is an offline research pipeline, not a ROS estimator or control signal. Train with distinct whole-run IDs:

~~~
for id in 20261217T151659Z_4994bc66 20261217T153057Z_81901748 20261217T152245Z_5fdadef6 20261217T154230Z_4c171c0f; do
  python3 ~/Desktop/iot/scripts/ml/prepare_dataset.py \
    --raw-dir ~/Desktop/iot/data/raw \
    --output-dir ~/Desktop/iot/data/processed \
    --experiment-id "$id"
done

python3 ~/Desktop/iot/scripts/ml/train_slip_gru.py \
  --data-dir ~/Desktop/iot/data/processed \
  --train-id 20261217T151659Z_4994bc66 \
  --train-id 20261217T153057Z_81901748 \
  --validation-id 20261217T152245Z_5fdadef6 \
  --test-id 20261217T154230Z_4c171c0f \
  --output-dir ~/Desktop/iot/data/models \
  --epochs 8 --batch-size 32 --sequence-length 50 --device cpu
~~~

This initial test was worse than the zero-slip baseline and produced many false positives. The checkpoint is for pipeline testing only. Detailed results are in docs/STAGE4_GRU_VALIDATION.md. Prediction-only inference:

~~~
python3 ~/Desktop/iot/scripts/ml/predict_slip_gru.py \
  --checkpoint ~/Desktop/iot/data/models/slip_gru_20261217T151659Z_4994bc66_multi.pt \
  --csv ~/Desktop/iot/data/raw/20261217T154230Z_4c171c0f.csv \
  --output ~/Desktop/iot/data/predictions/figure_eight_gru.csv \
  --device cpu
~~~

The inference script reads sensor, command, and Twin features and writes predictions without ground-truth columns.

## Current limitations

A full inertial EKF beyond the current planar pose/gyro-bias filter, validated moving visual odometry, a useful generalizing slip model, uncertainty calibration, online parameter updates, actual slip compensation, corrected final odometry, RF/XGBoost benchmarks, and a full experiment-analysis dashboard are not implemented. The live dashboard provides simulation telemetry and teleoperation only. A constrained RLS calibration core passes synthetic checks but is not wired to ROS because its metric visual-motion input remains unvalidated. The rule-based decision manager only gates possible updates. The host lacks controller_manager and gz_ros2_control, and uses a velocity-target ramp instead of torque control.
