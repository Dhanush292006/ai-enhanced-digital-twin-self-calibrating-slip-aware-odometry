# Raw experiment recordings

Each experiment has an immutable CSV and JSON metadata file. Ground truth is captured for offline labels and evaluation only; online estimator nodes do not subscribe to it. Some existing raw CSVs contain a legacy *_slip_ratio_symmetric field with a max denominator. Do not train from that field. Run scripts/ml/prepare_dataset.py to create processed CSVs with the bounded sum-denominator label (tread - ground speed) / max(abs(tread) + abs(ground speed), slip_floor).

| Experiment ID | Rows | Quality status | Use |
|---|---:|---|---|
| 20261217T152245Z_5fdadef6 | 752 | Fresh-start low-friction straight | Primary Stage 3 low-friction run |
| 20261217T153057Z_81901748 | 751 | Fresh-start normal-friction straight | Condition comparison and GRU training |
| 20261217T154230Z_4c171c0f | 1,251 | Complete normal-friction figure-eight | Held-out trajectory for GRU validation |
| 20261217T151659Z_4994bc66 | 1,251 | Low-friction segment after prior movement | GRU training; use velocity/label fields, not initial absolute pose |
| 20261217T151255Z_72fdd42e | 601 | Stationary recorder check | Exclude from motion metrics and training |
| 20261217T151613Z_df80b2b8 | 401 | Stationary recorder check | Exclude from motion metrics and training |
| 20261217T154027Z_34d08184 | 751 | Figure-eight profile capture ended early | Exclude as incomplete profile |
| 20261217T160701Z_5e8eb79d | 994 | Recorder ended as circle profile began; 0.019 m travel | Exclude from motion comparisons |
| 20261217T160856Z_6e1b9391 | 3,001 | Complete normal-friction circle; early EKF bias gate | Exploratory EKF tuning run |
| 20261217T161521Z_eff6be0b | 3,001 | Complete normal-friction circle; EKF bias gate 0.02 rad/s | Stage 5 EKF validation |
| 20261217T162819Z_a4da466f | 3,000 | Normal-friction straight-plus-circle decision-manager telemetry | Stage 7 manager verification; not a performance benchmark |

The primary low-friction straight run moved 2.376 m in 15.02 simulation seconds. The normal figure-eight run moved 2.681 m in 25 seconds and spans both x/y signs. The Stage 5 circle traveled 2.975 m over 60 seconds; its motion profile was active for 9.9 seconds. Sample metrics and plots are stored under data/evaluation/.
