# Experiment guide

## 1. Start the simulator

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

The rover spawns on the locally generated rocky alpine terrain mesh. Open **http://127.0.0.1:8080** on the same computer for the live camera, telemetry, driving decisions, and controls. The 120 m x 120 m terrain has a 0.25 m sampling interval and geology-specific collision friction. It is inspired by Gardetta Pass and Campo Imperatore but is not a surveyed DEM. For a level-only control run, restart with `world:=smooth_terrain.sdf`.

Use research_lab.sdf for normal friction. Prefer a fresh simulation for each comparative run.

For hill-climb and slip tests, keep the terrain friction at the material values and vary wheel friction with nonzero Gazebo wheel-slip compliance:

~~~
ros2 launch research_bringup sim.launch.py \
  world:=mountain_terrain.sdf headless:=false dashboard:=true \
  left_friction:=0.35 right_friction:=0.35 \
  left_slip:=0.02 right_slip:=0.02
~~~

Start the recorder, then send a slow straight profile to climb the first ridge:

~~~
python3 ~/Desktop/iot/scripts/run_motion_profile.py \
  --profile straight --duration 12 --linear-speed 0.25
~~~

## 2. Start the recorder

In a second sourced terminal:

~~~
python3 ~/Desktop/iot/scripts/record_trajectory.py \
  --output-dir ~/Desktop/iot/data/raw \
  --name low_friction_figure_eight \
  --ground-condition low_mu_0.02 \
  --duration 25
~~~

Duration uses simulation seconds. The recorder prints a unique experiment ID and writes CSV plus JSON metadata.

## 3. Choose a motion profile

Publish a five-second straight command:

~~~
ros2 topic pub -r 10 --times 50 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.6}}'
~~~

Or run the supported profile publisher in a third terminal:

~~~
python3 ~/Desktop/iot/scripts/run_motion_profile.py \
  --profile figure_eight --duration 20 --axis-a 0.35 --axis-b 0.35
~~~

Circular motion is also available:

~~~
python3 ~/Desktop/iot/scripts/run_motion_profile.py \
  --profile circle --duration 10 --linear-speed 0.3 --angular-speed 0.8
~~~

Start the recorder before motion. For an acceleration/steady slip report, run the slip probe while the recorder is active:

~~~
python3 ~/Desktop/iot/scripts/slip_probe.py \
  --speed 0.6 --duration 5 --csv /tmp/slip_probe.csv
~~~

## 4. Compute odometry and slip metrics

~~~
mkdir -p ~/Desktop/iot/data/evaluation
python3 ~/Desktop/iot/scripts/evaluate_trajectories.py \
  ~/Desktop/iot/data/raw/EXPERIMENT_ID.csv \
  --rpe-horizon 1.0 --min-wheel-rate 0.2 \
  --json ~/Desktop/iot/data/evaluation/EXPERIMENT_ID_metrics.json \
  --plot ~/Desktop/iot/data/evaluation/EXPERIMENT_ID_trajectories.png \
  --slip-plot ~/Desktop/iot/data/evaluation/EXPERIMENT_ID_slip.png
~~~

Check sample count, ground-truth travel, label range, and estimator coverage before using a run. Stationary startup checks and incomplete motion profiles are not motion experiments. Keep raw recordings immutable; the preparation script writes corrected bounded labels to data/processed/.

For camera experiments, inspect `visual_status_json`, `/odom/visual` coverage, PnP inliers, and reprojection error. The RGB-D visual odometry is experimental. The post-pairing-fix recording `20261217T165402Z_4753cd06` is stationary and must not be used to claim camera accuracy; see `docs/STAGE6_VISUAL_ODOMETRY.md` before treating any visual run as a baseline.

## 5. Train and test the initial GRU

Use distinct whole-run IDs. This example matches the recorded split:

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

The current test shows worse slip MAE than the zero-slip baseline. Do not use this checkpoint for control. The inference-only script writes predictions from sensor/command/Twin fields without ground-truth inputs:

~~~
python3 ~/Desktop/iot/scripts/ml/predict_slip_gru.py \
  --checkpoint ~/Desktop/iot/data/models/slip_gru_20261217T151659Z_4994bc66_multi.pt \
  --csv ~/Desktop/iot/data/raw/20261217T154230Z_4c171c0f.csv \
  --output ~/Desktop/iot/data/predictions/figure_eight_gru.csv \
  --device cpu
~~~

## 6. Dataset discipline

Keep raw files unchanged. Mark stationary and incomplete runs. Split by complete experiment IDs, not overlapping windows. For a final held-out condition, do not use that condition in training or validation. Repeat each experiment with several random seeds before making comparative claims.

## Current limits

Camera images and experimental RGB-D odometry diagnostics are recorded. Moving visual odometry remains unvalidated, and the constrained calibration core has only synthetic checks and is not wired to ROS. RF/XGBoost are unavailable because scikit-learn and xgboost are not installed. Online adaptive calibration, uncertainty-aware corrected odometry, full experiment-analysis dashboard, and paper exports remain outstanding. The local live dashboard is a ROS telemetry and teleoperation view, not a validated estimator.
