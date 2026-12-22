"""Constrained dual-regression RLS core for wheel geometry calibration.

Metric visual forward speed identifies the wheel radii while bias-corrected IMU
yaw rate identifies inverse wheel separation. Inputs must already pass the
independent decision manager and visual quality gates. This core is not wired
into the launch graph until moving RGB-D odometry is validated.
"""
from collections import deque
import math

import numpy as np


class ConstrainedCalibrationRLS:
    def __init__(self, left_radius=0.05, right_radius=0.05,
                 wheel_separation=0.30, forgetting_factor=0.9995,
                 radius_bounds=(0.035, 0.065),
                 separation_bounds=(0.24, 0.36), window_size=200,
                 min_excitation_ratio=0.01):
        if not 0.0 < forgetting_factor <= 1.0:
            raise ValueError('forgetting_factor must be in (0, 1]')
        self.radii = np.array([left_radius, right_radius], dtype=float)
        self.radius_bounds = tuple(map(float, radius_bounds))
        self.separation_bounds = tuple(map(float, separation_bounds))
        if len(self.radius_bounds) != 2 or not self.radius_bounds[0] < self.radius_bounds[1]:
            raise ValueError('radius_bounds must be an increasing pair')
        if (len(self.separation_bounds) != 2
                or not self.separation_bounds[0] < self.separation_bounds[1]):
            raise ValueError('separation_bounds must be an increasing pair')
        if not all(self.radius_bounds[0] <= radius <= self.radius_bounds[1]
                   for radius in self.radii):
            raise ValueError('initial wheel radii must be inside radius_bounds')
        if not self.separation_bounds[0] <= wheel_separation <= self.separation_bounds[1]:
            raise ValueError('initial wheel separation must be inside separation_bounds')
        if window_size < 20:
            raise ValueError('window_size must be at least 20 samples')
        self.radius_covariance = np.eye(2, dtype=float) * 0.01
        self.inverse_separation = 1.0 / float(wheel_separation)
        self.separation_variance = 4.0
        self.forgetting_factor = float(forgetting_factor)
        self.min_excitation_ratio = float(min_excitation_ratio)
        self.window_size = int(window_size)
        self.history = deque(maxlen=self.window_size)
        self.radius_measurement_variance = 0.0025
        self.separation_measurement_variance = 0.01
        self.accepted_radius_updates = 0
        self.accepted_separation_updates = 0

    @staticmethod
    def _finite(values):
        return all(math.isfinite(float(value)) for value in values)

    def _excitation(self):
        if len(self.history) < 20:
            return False, 0.0, False, False
        design = np.asarray([sample[0] for sample in self.history], dtype=float)
        gram = design.T @ design
        scale = np.sqrt(np.maximum(np.diag(gram), 1e-12))
        normalized = gram / np.outer(scale, scale)
        eigenvalues = np.linalg.eigvalsh(normalized)
        ratio = float(max(0.0, eigenvalues[0]) / max(eigenvalues[-1], 1e-12))
        straight = any(abs(wl + wr) > 1.0 and abs(wl - wr) < 0.15 * max(abs(wl), abs(wr), 1.0)
                       for _, wl, wr, yaw_delta in self.history if yaw_delta is not None)
        turning = any(abs(yaw_delta) > 0.12 for _, _, _, yaw_delta in self.history
                      if yaw_delta is not None)
        observable = ratio >= self.min_excitation_ratio and straight and turning
        return observable, ratio, straight, turning

    def observe(self, left_wheel_radps, right_wheel_radps, visual_forward_mps,
                gyro_z_radps, gyro_bias_radps=0.0, calibration_allowed=False,
                slip_suspected=True, visual_confidence=0.0,
                imu_variance=math.inf, visual_inliers=0,
                visual_reprojection_rmse_px=math.inf):
        values = (left_wheel_radps, right_wheel_radps, visual_forward_mps,
                  gyro_z_radps, gyro_bias_radps, visual_confidence,
                  imu_variance, visual_reprojection_rmse_px)
        if not self._finite(values):
            return self._result(False, 'non_finite_measurement')
        wl, wr, visual_v, gyro, bias = map(float, values[:5])
        confidence, imu_var, rmse = map(float, values[5:8])
        inliers = int(visual_inliers)
        if not calibration_allowed:
            return self._result(False, 'decision_manager_rejected')
        if slip_suspected:
            return self._result(False, 'slip_suspected')
        if (confidence < 0.70 or imu_var > 0.05 or inliers < 20 or rmse > 1.5):
            return self._result(False, 'sensor_quality_gate')
        if abs(wl) + abs(wr) < 0.5:
            return self._result(False, 'insufficient_wheel_motion')

        yaw_rate = gyro - bias
        radius_regressor = np.array([0.5 * wl, 0.5 * wr], dtype=float)
        yaw_regressor_value = self.radii[1] * wr - self.radii[0] * wl
        self.history.append((radius_regressor, wl, wr, yaw_regressor_value))
        observable, excitation_ratio, straight, turning = self._excitation()
        if not observable:
            return self._result(False, 'insufficient_observability', excitation_ratio,
                                 straight, turning)

        radius_updated = self._rls_vector(
            radius_regressor, visual_v, self.radius_measurement_variance)
        if radius_updated:
            self.accepted_radius_updates += 1

        yaw_regressor_value = self.radii[1] * wr - self.radii[0] * wl
        separation_updated = False
        if abs(yaw_regressor_value) >= 0.15:
            separation_updated = self._rls_scalar(
                yaw_regressor_value, yaw_rate, self.separation_measurement_variance)
            if separation_updated:
                self.accepted_separation_updates += 1

        if radius_updated or separation_updated:
            reason = 'updated'
        else:
            reason = 'parameter_bound_rejected'
        return self._result(True, reason, excitation_ratio, straight, turning,
                            radius_updated, separation_updated)

    def _rls_vector(self, regressor, measurement, measurement_variance):
        p = self.radius_covariance
        denominator = self.forgetting_factor + measurement_variance + regressor @ p @ regressor
        gain = p @ regressor / denominator
        candidate = self.radii + gain * (measurement - regressor @ self.radii)
        if np.any(candidate < self.radius_bounds[0]) or np.any(candidate > self.radius_bounds[1]):
            return False
        self.radius_covariance = (p - np.outer(gain, regressor) @ p) / self.forgetting_factor
        self.radius_covariance = 0.5 * (self.radius_covariance + self.radius_covariance.T)
        self.radii = candidate
        return True

    def _rls_scalar(self, regressor, measurement, measurement_variance):
        p = self.separation_variance
        denominator = self.forgetting_factor + measurement_variance + regressor * regressor * p
        gain = p * regressor / denominator
        candidate = self.inverse_separation + gain * (measurement - regressor * self.inverse_separation)
        minimum_inverse = 1.0 / self.separation_bounds[1]
        maximum_inverse = 1.0 / self.separation_bounds[0]
        if not minimum_inverse <= candidate <= maximum_inverse:
            return False
        self.separation_variance = max(1e-12, (p - gain * regressor * p) / self.forgetting_factor)
        self.inverse_separation = candidate
        return True

    def _result(self, eligible, reason, excitation_ratio=0.0, straight=False,
                turning=False, radius_updated=False, separation_updated=False):
        observable, _, _, _ = self._excitation()
        history_factor = min(1.0, len(self.history) / max(1, self.window_size))
        excitation_factor = min(1.0, max(0.0, excitation_ratio / 0.1))
        confidence = history_factor * excitation_factor if observable else 0.0
        return {
            'left_radius_m': float(self.radii[0]),
            'right_radius_m': float(self.radii[1]),
            'wheel_separation_m': float(1.0 / self.inverse_separation),
            'confidence': float(confidence),
            'eligible': bool(eligible),
            'reason': reason,
            'radius_updated': bool(radius_updated),
            'separation_updated': bool(separation_updated),
            'excitation_ratio': float(excitation_ratio),
            'has_straight_excitation': bool(straight),
            'has_turn_excitation': bool(turning),
            'accepted_radius_updates': self.accepted_radius_updates,
            'accepted_separation_updates': self.accepted_separation_updates,
        }
