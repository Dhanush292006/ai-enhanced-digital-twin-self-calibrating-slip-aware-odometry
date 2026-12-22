# Research methodology

## Research question

This study asks whether wheel-ground slip and persistent kinematic parameter errors can be separated and corrected to reduce differential-drive odometry drift. The verified system currently provides Gazebo experiments, encoder/scalar-fusion/EKF odometry, a mathematical Twin, ground-truth-derived labels, offline metrics, and a first GRU learning pipeline. It does not yet provide adaptive calibration or corrected final odometry.

## Simulation and measurement sources

The rover uses nominal wheel radius 0.05 m and wheel separation 0.30 m. Gazebo publishes wheel-joint states, IMU data, RGB camera frames, and an independent model pose stream. Encoder odometry uses wheel state; the scalar fusion and Twin also consume IMU yaw rate.

The recorder aligns sensor/estimate samples to ground-truth pose timestamps. Ground truth is only read by the recorder/evaluator for labels and metrics. Online odometry and GRU inference do not read ground truth. Raw recordings stay immutable; corrected bounded labels for existing files are generated under data/processed/.

## Slip labels

For each wheel, tread speed is s_i=r_i*w_i. From ground-truth chassis forward speed v and yaw rate w, wheel-center ground speed is uL=v-(b/2)w or uR=v+(b/2)w.

The bounded slip label is:

~~~
slip_i = (s_i - u_i) / max(abs(s_i) + abs(u_i), slip_floor)
~~~

Here s_i is wheel tread speed and u_i is wheel-center ground speed. The sum denominator bounds the label to [-1, 1]. The older raw *_slip_ratio_symmetric fields used max(abs(s_i), abs(u_i)) and are not valid bounded labels; immutable raw files are retained, and scripts/ml/prepare_dataset.py creates corrected labels in data/processed/. The legacy tread-normalized label is retained for Stage 1 comparison and can exceed one during wheel rundown. Labels use pose differences and nominal wheel geometry rather than direct contact-velocity sensing.

## Odometry metrics

The evaluator reports raw world-frame position RMSE and start-aligned ATE after one SE(2) transform from the first paired pose. It reports orientation RMSE and relative pose error at configurable horizons (one second by default). Slip summaries can exclude wheel rates below a selected threshold.

## Initial GRU experiment

The model consumes 16 features: left/right wheel rates, IMU linear acceleration and angular velocity, commanded velocities, Twin wheel-speed predictions, Twin yaw-rate residual, and confidence. It uses 50-sample windows and a stacked 64/32-unit GRU. Training normalization is fitted only on training experiment IDs. Complete experiments are split before window construction.

A separate four-state encoder/IMU EKF was added as a conventional baseline; its single circle evaluation is reported in docs/STAGE5_EKF_VALIDATION.md. It did not outperform scalar fusion or the Twin in that run.

The executed split used two training runs (low and normal friction), a held-out low-friction straight run for validation, and a normal-friction figure-eight for test. With corrected bounded labels, test MAE was 0.1192 left and 0.0620 right, versus zero-slip baseline MAE of 0.0315 and 0.0385. The model made 207 left-wheel and 1 right-wheel false-positive predictions and missed all 50 positive right-wheel windows. It is an initial failed generalization check, not a working estimator.

## Current controlled experiments

Under the same five-second straight command, the low-friction probe measured acceleration mean tread-normalized slip 0.5158 per wheel; normal friction measured 0.0150. Normal-friction figure-eight tests show fusion and the Twin track orientation more closely than encoder-only integration in this single run. See docs/STAGE3_VALIDATION.md for all values.

## Planned evaluation

Future experiments need repeated seeds, straight/circular/figure-eight/turn-rich motions, low/medium/high/mixed/asymmetric friction, sensor bias/noise, and kinematic mismatch. All ML data splits must be grouped by complete experiment and operating condition. Future comparisons should include conventional odometry, full EKF, metric visual odometry when depth is available, Twin, GRU, RF/XGBoost, AI calibration management, and the complete corrected system.

ATE/RPE, slip regression/classification, wheel parameter errors/convergence, latency, and ablations must be computed from recorded runs. No result should be presented as improvement without repeated held-out comparisons.
