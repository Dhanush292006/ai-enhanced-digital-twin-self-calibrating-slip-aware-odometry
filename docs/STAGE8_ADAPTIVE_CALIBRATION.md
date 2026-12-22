# Stage 8 — constrained adaptive calibration core

## Model

With synchronized wheel angular rates `wl`, `wr`, metric body-forward visual speed `v_vis`, and gyro yaw rate corrected by an independent gyro-bias estimate `g`, the core uses two regressions:

```text
v_vis = 0.5 * wl * rL + 0.5 * wr * rR
g     = (rR * wr - rL * wl) * (1 / b)
```

Metric visual speed supplies the absolute distance scale. Wheel rates plus yaw rate alone identify radius-to-separation ratios, not all three metric parameters independently. The implementation maintains separate recursive least-squares estimates for `[rL, rR]` and `1/b`, applies forgetting, checks a recent wheel-rate excitation window, and constrains radii and separation to configured physical bounds.

Every observation is rejected unless an upstream decision allows calibration, slip is not suspected, the visual confidence/inlier/reprojection checks pass, the IMU variance is acceptable, and the wheels are moving. The core requires straight and turning excitation with a non-degenerate radius regressor before accepting updates.

## Verification and limits

`scripts/test_adaptive_calibration_core.py` passes deterministic checks for the decision/slip/quality gates and converges to synthetic parameters `(rL=0.052 m, rR=0.048 m, b=0.32 m)` from nominal initialization under mixed straight and turn excitation.

This is currently a tested mathematical core only. It is not a ROS node, does not publish calibration topics, and is not connected to the Digital Twin. It must remain disconnected until RGB-D visual odometry passes moving-path validation; its synthetic measurements do not establish real sensor reliability or convergence. No calibration result from this test is an experimental result.
