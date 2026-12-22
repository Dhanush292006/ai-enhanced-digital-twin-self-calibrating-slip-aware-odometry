# Model artifacts

The checkpoint ending in _multi.pt is the final two-run GRU pipeline result using corrected sum-denominator bounded slip labels prepared under data/processed/. Its training IDs are a low-friction segment and a normal-friction straight run; validation is a separate low-friction straight run; test is a normal-friction figure-eight.

On the held-out test, left/right slip MAE was 0.1192/0.0620 versus a zero-slip baseline of 0.0315/0.0385. The classifier made 207 left and 1 right false-positive predictions and missed all 50 positive right-wheel windows. The checkpoint is retained for pipeline inspection only and is not connected to ROS or robot control.

Other checkpoints and results are earlier exploratory single-training-run jobs. Do not treat them as final benchmarks. Random Forest and XGBoost were not run because their Python packages are absent.
