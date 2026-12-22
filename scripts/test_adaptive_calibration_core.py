#!/usr/bin/env python3
"""Deterministic checks for constrained wheel-geometry RLS."""
import math
import os
import sys

workspace = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(workspace, 'ros2_ws', 'src', 'research_estimation'))

from research_estimation.adaptive_calibration_core import ConstrainedCalibrationRLS


def check_gates():
    estimator = ConstrainedCalibrationRLS()
    values = dict(left_wheel_radps=4.0, right_wheel_radps=4.0,
                  visual_forward_mps=0.2, gyro_z_radps=0.0,
                  visual_confidence=0.95, imu_variance=0.002,
                  visual_inliers=40, visual_reprojection_rmse_px=0.2)
    result = estimator.observe(**values, calibration_allowed=False, slip_suspected=False)
    assert result['reason'] == 'decision_manager_rejected'
    result = estimator.observe(**values, calibration_allowed=True, slip_suspected=True)
    assert result['reason'] == 'slip_suspected'
    result = estimator.observe(**{**values, 'visual_confidence': 0.2},
                               calibration_allowed=True, slip_suspected=False)
    assert result['reason'] == 'sensor_quality_gate'
    assert estimator.accepted_radius_updates == 0
    assert estimator.accepted_separation_updates == 0


def check_unobservable_motion_is_rejected():
    estimator = ConstrainedCalibrationRLS()
    result = None
    for _ in range(40):
        result = estimator.observe(
            left_wheel_radps=4.0, right_wheel_radps=4.0,
            visual_forward_mps=0.2, gyro_z_radps=0.0,
            calibration_allowed=True, slip_suspected=False,
            visual_confidence=0.95, imu_variance=0.002,
            visual_inliers=40, visual_reprojection_rmse_px=0.2)
    assert result is not None and result['reason'] == 'insufficient_observability'
    assert not result['eligible']
    assert estimator.accepted_radius_updates == 0
    assert estimator.accepted_separation_updates == 0


def check_parameter_convergence():
    true_left, true_right, true_separation = 0.052, 0.048, 0.32
    estimator = ConstrainedCalibrationRLS(window_size=240)
    result = None
    # Straight segments excite mean wheel scale. Opposite turns provide an
    # independent wheel-rate ratio and metric yaw excitation.
    trajectory = ([(4.0, 4.0)] * 60 + [(2.0, 8.0)] * 60
                  + [(4.0, 4.0)] * 60 + [(8.0, 2.0)] * 60)
    for index, (wl, wr) in enumerate(trajectory):
        visual_v = 0.5 * (true_left * wl + true_right * wr)
        gyro = (true_right * wr - true_left * wl) / true_separation
        gyro += 0.003 * math.sin(index * 0.37)
        result = estimator.observe(
            left_wheel_radps=wl, right_wheel_radps=wr,
            visual_forward_mps=visual_v, gyro_z_radps=gyro,
            gyro_bias_radps=0.0, calibration_allowed=True,
            slip_suspected=False, visual_confidence=0.95,
            imu_variance=0.002, visual_inliers=40,
            visual_reprojection_rmse_px=0.2)
    assert result is not None and result['eligible']
    assert result['has_straight_excitation'] and result['has_turn_excitation']
    assert abs(result['left_radius_m'] - true_left) < 0.001
    assert abs(result['right_radius_m'] - true_right) < 0.001
    assert abs(result['wheel_separation_m'] - true_separation) < 0.01
    assert result['accepted_radius_updates'] > 0
    assert result['accepted_separation_updates'] > 0
    assert result['confidence'] > 0.5
    assert result['reason'] == 'updated'


if __name__ == '__main__':
    check_gates()
    check_unobservable_motion_is_rejected()
    check_parameter_convergence()
    print('Adaptive calibration core checks passed: quality gates, unobservable-motion rejection, bounded RLS convergence')
