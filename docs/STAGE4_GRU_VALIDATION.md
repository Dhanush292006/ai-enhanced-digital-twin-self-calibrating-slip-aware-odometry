# Stage 4 validation: initial GRU training and inference

## Pipeline

Raw experiment CSVs remain immutable. scripts/ml/prepare_dataset.py creates processed CSVs with corrected bounded labels from raw tread and wheel-center ground speeds, preserving the source SHA-256 in metadata. The PyTorch pipeline loads those processed CSVs, fills missing features by a per-trajectory zero-order hold, constructs 50-sample windows, and splits by complete experiment ID before window construction. Training uses a two-layer 64/32-unit GRU and Adam. Feature normalization and residual scaling are fitted on training experiments only. The model predicts left/right bounded slip and left/right tread-to-ground motion residuals.

Online inference uses wheel rates, IMU, command, and Twin residual/confidence features. It does not read ground-truth columns when forming predictions. The separate prediction CSV contains predictions only. The model is not connected to ROS topics or corrected odometry.

## Executed split

CPU training ran for eight epochs with seed 17:

- Train: 20261217T151659Z_4994bc66 (low friction) and 20261217T153057Z_81901748 (normal friction), 1,904 sequence windows total.
- Validation: 20261217T152245Z_5fdadef6 (fresh low-friction straight), 703 windows.
- Test: 20261217T154230Z_4c171c0f (normal-friction figure-eight), 1,202 windows.
- Best validation checkpoint: epoch 3, scaled multi-output MSE 0.8519. Training and evaluation use the corrected bounded labels, not the legacy max-denominator fields in the original raw CSVs.

The split uses distinct experiment IDs; windows from different experiments are never combined.

## Held-out figure-eight result

Slip classification uses absolute bounded slip threshold 0.2. The test trajectory contained 34 positive left-wheel windows and 50 positive right-wheel windows.

| Target | GRU MAE | Zero-slip MAE | GRU precision | GRU recall | GRU F1 |
|---|---:|---:|---:|---:|---:|
| Left bounded slip | 0.11918 | 0.03145 | 0.108 | 0.735 | 0.188 |
| Right bounded slip | 0.06197 | 0.03852 | 0.000 | 0.000 | 0.000 |

The GRU made 207 left and 1 right false-positive predictions. Left-wheel recall came with poor precision; the model missed all 50 positive right-wheel windows. Its regression MAE exceeded the zero-slip baseline on both wheels. This is a failed initial generalization check; the checkpoint is for pipeline inspection only and must not drive robot control.

The model artifacts are in data/models/, the test prediction export is data/models/slip_gru_20261217T151659Z_4994bc66_multi_test_predictions.csv, and the prediction-only inference output is data/predictions/20261217T154230Z_4c171c0f_gru.csv. That inference CSV contains predictions without actual or ground-truth label columns.

## Limits and next work

There is one run per split, one seed, and one test motion/condition. The result does not establish generalization. Random Forest and XGBoost were not run because scikit-learn and xgboost are absent on this host. CUDA is unavailable, so training used CPU.

The model has no calibrated uncertainty output. A separate rule-based decision manager is now implemented and validated in docs/STAGE7_DECISION_MANAGER.md, but no GRU ROS node or corrected odometry is present. More varied, repeated training/validation trajectories and further tuning are required before comparing the proposed method with classical baselines.
