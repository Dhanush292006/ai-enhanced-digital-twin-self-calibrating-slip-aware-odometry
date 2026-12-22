"""Transparent rules for transient-slip suspicion and calibration gating."""
import math
import statistics


def evaluate_decision(residual_history, excitation_history, current_residual,
                      ekf_innovation_rate, twin_confidence, twin_yaw_variance,
                      imu_variance, imu_fresh, wheel_fresh, residual_fresh,
                      command_fresh, left_rate, right_rate,
                      slip_threshold=0.12, stable_window=25,
                      stable_std_threshold=0.03):
    """Return rule outputs; a persistent residual is only a calibration cue.

    A wheel/IMU discrepancy alone cannot prove whether slip or parameter error
    caused it. The returned persistent-mismatch flag is therefore a cue for a
    separately gated estimator, not a diagnosis or parameter update.
    """
    residuals = [float(v) for v in residual_history if math.isfinite(float(v))]
    current_residual = float(current_residual) if current_residual is not None else math.inf
    ekf_innovation_rate = float(ekf_innovation_rate) if ekf_innovation_rate is not None else math.inf
    confidence = float(twin_confidence) if twin_confidence is not None else 0.0
    yaw_variance = float(twin_yaw_variance) if twin_yaw_variance is not None else math.inf
    imu_variance = float(imu_variance) if imu_variance is not None else math.inf

    residual_stable = (len(residuals) >= stable_window
                       and statistics.pstdev(residuals[-stable_window:]) < stable_std_threshold)
    mean_abs_residual = (statistics.mean(abs(v) for v in residuals[-stable_window:])
                         if len(residuals) >= stable_window else None)
    slip_suspected = (abs(current_residual) > slip_threshold
                      or abs(ekf_innovation_rate) > slip_threshold
                      or confidence < 0.35)
    persistent_mismatch = (residual_stable and mean_abs_residual is not None
                           and 0.05 < mean_abs_residual <= slip_threshold
                           and not slip_suspected)
    sensor_reliable = (imu_fresh and wheel_fresh and residual_fresh
                       and math.isfinite(imu_variance) and imu_variance <= 0.05
                       and math.isfinite(yaw_variance) and yaw_variance <= 0.1
                       and math.isfinite(confidence) and confidence >= 0.35)

    commands = list(excitation_history)
    wheel_excited = any(abs(l) + abs(r) > 0.5 for _, _, l, r in commands)
    has_straight_motion = any(abs(v) >= 0.1 and abs(w) < 0.1 and abs(l) + abs(r) > 0.5
                              for v, w, l, r in commands)
    has_turn_motion = any(abs(w) >= 0.15 and abs(l) + abs(r) > 0.5
                          for _, w, l, r in commands)
    sufficient_excitation = (command_fresh and wheel_excited
                             and has_straight_motion and has_turn_motion)
    observation_rejected = not sensor_reliable or slip_suspected or not command_fresh
    calibration_update_allowed = (sensor_reliable and sufficient_excitation
                                  and residual_stable and not slip_suspected)
    base_confidence = max(0.0, min(1.0, confidence))
    residual_factor = (math.exp(-abs(current_residual) / slip_threshold)
                       if math.isfinite(current_residual) else 0.0)
    variance_factor = (math.exp(-max(0.0, yaw_variance) / 0.1)
                       if math.isfinite(yaw_variance) else 0.0)
    stability_factor = 1.0 if residual_stable else 0.5
    calibration_confidence = max(0.0, min(1.0,
        base_confidence * residual_factor * variance_factor * stability_factor
        * float(sensor_reliable and sufficient_excitation)))

    return {
        'slip_suspected': slip_suspected,
        'compensation_requested': slip_suspected,
        'sensor_reliable': sensor_reliable,
        'calibration_update_allowed': calibration_update_allowed,
        'observation_rejected': observation_rejected,
        'sufficient_excitation': sufficient_excitation,
        'residual_stable': residual_stable,
        'persistent_model_mismatch_suspected': persistent_mismatch,
        'calibration_confidence': calibration_confidence,
        'mean_abs_residual': mean_abs_residual,
    }
