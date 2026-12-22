# Stage 3 validation: recording and offline evaluation

Executed 2026-12-17 with ROS 2 Jazzy and Gazebo Sim 8. The colcon build completed for research_robot, research_estimation, and research_bringup. These original Stage 3 recordings predate /odom/ekf; the later EKF circle evaluation is in docs/STAGE5_EKF_VALIDATION.md.

## Recorded motion runs

A fresh low-friction straight run, experiment 20261217T152245Z_5fdadef6, recorded 752 samples over 15.02 simulation seconds and 2.376 m ground-truth travel. A fresh normal-friction straight run, 20261217T153057Z_81901748, recorded 751 samples over 15.0 seconds. A complete normal-friction figure-eight run, 20261217T154230Z_4c171c0f, recorded 1,251 samples over 25 seconds and 2.681 m of ground-truth travel.

The figure-eight ground-truth path spanned x=[-0.323, 0.377] m and y=[-0.250, 0.308] m. A previous partial figure-eight recording ended before its command profile completed and is excluded.

The clean low-friction straight run had the following sample coverage:

| Signal | Samples |
|---|---:|
| Ground truth pose | 752 |
| Wheel positions and rates | 752 |
| IMU | 752 |
| Camera image timestamps | 590 |
| Encoder odometry | 752 |
| Encoder/IMU fusion | 752 |
| Digital Twin odometry | 752 |
| Twin prediction residual | 749 |
| Recomputed bounded slip labels | 751 |

The same slip probe and command measured low-friction acceleration tread-normalized slip of 0.5158 mean and 0.6121 peak per wheel; steady-phase mean was 0.0563. On normal friction, acceleration mean was 0.0150 and peak 0.1168; steady mean was 0.0000 and peak 0.0020. These probe statistics use the legacy tread-speed denominator.

## Odometry metrics

The evaluator reports start-aligned ATE after one SE(2) alignment at the first paired pose, world-frame position RMSE, orientation RMSE, and one-second translation RPE. These are single-run results, not averages over seeds.

| Run and estimator | ATE RMSE (m) | World-frame position RMSE (m) | 1 s translation RPE RMSE (m) | Orientation RMSE |
|---|---:|---:|---:|---:|
| Low-friction straight — encoder | 0.26053 | 0.26053 | 0.09314 | ~0 deg |
| Low-friction straight — encoder + IMU | 0.26058 | 0.26058 | 0.09321 | 0.0447 deg |
| Low-friction straight — Digital Twin | 0.26050 | 0.26050 | 0.09312 | 0.0454 deg |
| Normal straight — encoder | 0.00397 | 0.00397 | 0.00199 | ~0 deg |
| Normal straight — encoder + IMU | 0.00415 | 0.00415 | 0.00194 | 0.0308 deg |
| Normal straight — Digital Twin | 0.00424 | 0.00423 | 0.00236 | 0.0319 deg |
| Normal figure-eight — encoder | 0.19156 | 0.19156 | 0.00422 | 20.68 deg |
| Normal figure-eight — encoder + IMU | 0.01965 | 0.01968 | 0.00136 | 2.44 deg |
| Normal figure-eight — Digital Twin | 0.00616 | 0.00617 | 0.00137 | 1.01 deg |

On this figure-eight, IMU yaw-rate fusion reduced orientation error compared with encoder-only integration; the Twin had the lowest reported pose errors. This is one run and does not establish statistical or general performance. In the straight run, the three estimators performed similarly.

Corrected bounded labels use (tread speed - wheel-center ground speed) / max(abs(tread speed) + abs(wheel-center ground speed), slip_floor), which stays in [-1, 1]. The raw CSVs are preserved; their legacy *_slip_ratio_symmetric columns use a max denominator and are not used. Labels were recomputed into data/processed/ and by the evaluator from the raw tread and ground-speed fields. At a minimum wheel rate of 0.2 rad/s, the clean low-friction run had mean absolute bounded slip 0.2134 and peak 0.9094 over 289 moving samples per side. The normal figure-eight means were 0.0395 left and 0.0477 right, with peaks 0.6210 and 0.6495.

Plots and JSON metrics for each run are in data/evaluation/. The primary low-friction plots are 20261217T152245Z_5fdadef6_trajectories.png and 20261217T152245Z_5fdadef6_slip.png. The figure-eight plot is 20261217T154230Z_4c171c0f_trajectories.png.

## Data limits

Two earlier recorder checks, IDs 20261217T151255Z_72fdd42e and 20261217T151613Z_df80b2b8, were stationary with zero wheel rate and zero ground-truth displacement. A 25-second segment, 20261217T151659Z_4994bc66, began after earlier movement and has a 0.502 m initial estimator/ground-truth offset. A 15-second figure-eight capture, 20261217T154027Z_34d08184, ended before its profile completed. These remain indexed but are excluded from clean trajectory comparisons.

Ground truth is consumed only by the recorder/evaluator for labels and metrics, never by online estimators. Wheel-center ground speed is inferred from base velocity and yaw rate; direct contact velocity is not separately sensed.
