# Stage 6 — RGB-D visual odometry

## Implementation

The rover publishes RGB and registered depth images. The `visual_odometry` node pairs each RGB frame with the closest unused depth frame from a short timestamped buffer, detects ORB features, applies a descriptor ratio test, back-projects previous-frame pixels using depth and camera intrinsics, and estimates camera motion with RANSAC PnP. It integrates the inverse camera transform and applies the fixed base-to-camera extrinsic to publish `/odom/visual`. `/visual/relative_motion` and `/visual/status` provide per-frame diagnostics. A physical speed/rotation guard and small-motion deadbands reject implausible updates.

Ground truth is not an input to this node. It is used by the separate recorder and evaluator only.

## Verification

- `colcon build --symlink-install` succeeds for all three workspace packages after removing build artifacts that pointed to an older workspace path.
- `scripts/test_visual_odometry_core.py` passes synthetic metric-PnP, reprojection, camera-extrinsic, and forward-pose-integration checks.
- The EKF and calibration-decision deterministic checks also pass in the same rebuilt workspace.
- The first moving RGB-D circle recording, `20261217T164618Z_0f06a720`, was captured before the buffered RGB/depth pairing change. It recorded 3,001 ground-truth samples over 60 seconds, with 2.957 m of ground-truth travel. Visual ATE was 0.5504 m and orientation RMSE was 86.69°. The recorded visual statuses included 969 unsynchronized-frame rejections, 81 motion-bound rejections, 29 insufficient-PnP cases, and 60 insufficient-feature cases. This run is a failed exploratory result, not a baseline.
- The post-change recording, `20261217T165402Z_4753cd06`, captured 2,994 rows over 60 seconds and has no `rgb_depth_not_synchronized` status. However, no motion command was applied and ground-truth travel was 0 m. It confirms only that the stationary stream did not report timestamp rejection; it cannot establish moving visual-odometry accuracy.

## Current status and next validation

RGB-D PnP is implemented and the math core passes deterministic checks, but the odometry is **experimental and not validated on a moving trajectory with the new pairing code**. Do not use it as a trusted baseline or fuse it into `/odom/final`.

The next required validation is a fresh moving trajectory with the buffered pairing implementation. Preserve the raw run, verify that the robot actually moved, review status/reprojection/inlier distributions, and calculate ATE/RPE before changing motion integration or claiming improvement. Runtime validation must run in an environment that allows ROS 2 DDS sockets and Gazebo's writable configuration/log directories.
