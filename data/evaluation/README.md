# Evaluation outputs

Metrics JSON and figures are generated from the corresponding raw CSV. Each comparison is specific to its recorded run and operating condition.

- Stage 3 fresh-start straight and figure-eight comparisons: IDs 20261217T152245Z_5fdadef6, 20261217T153057Z_81901748, and 20261217T154230Z_4c171c0f; see docs/STAGE3_VALIDATION.md.
- Selected Stage 5 EKF comparison: ID 20261217T161521Z_eff6be0b; see docs/STAGE5_EKF_VALIDATION.md.
- Stage 7 decision-manager telemetry: ID 20261217T162819Z_a4da466f; see docs/STAGE7_DECISION_MANAGER.md.
- ID 20261217T160701Z_5e8eb79d is an incomplete-motion capture with only 0.019 m travel. Exclude it from motion comparisons.
- ID 20261217T160856Z_6e1b9391 is a complete but exploratory EKF tuning run. Do not use it as an independent validation result.

Older metrics may not include /odom/ekf because those recordings predate the EKF node. The evaluator marks missing estimator samples instead of inferring them.
