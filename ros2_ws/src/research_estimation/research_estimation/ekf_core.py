"""Small error-state EKF for differential-drive pose and IMU yaw bias."""
import math

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class KinematicImuEKF:
    """Fuse encoder forward motion, encoder yaw increments, and IMU yaw rate.

    State order is [x, y, yaw, gyro_z_bias]. Encoder yaw is downweighted as
    disagreement with the bias-corrected IMU rate grows, which limits the effect
    of wheel slip on heading. No ground-truth input is used.
    """
    def __init__(self, slip_adaptation_gain=5.0, encoder_yaw_noise_std=0.015,
                 bias_random_walk=1e-6, bias_adaptation_threshold=0.02):
        self.state = np.zeros(4, dtype=float)
        self.P = np.diag([1e-4, 1e-4, 0.05, 0.01]).astype(float)
        self.slip_adaptation_gain = float(slip_adaptation_gain)
        self.encoder_yaw_noise_std = float(encoder_yaw_noise_std)
        self.bias_random_walk = float(bias_random_walk)
        self.bias_adaptation_threshold = float(bias_adaptation_threshold)

    def step(self, linear_speed, encoder_yaw_rate, gyro_yaw_rate, dt,
             gyro_variance=0.01, linear_speed_variance=0.0004):
        if not (0.0 < dt <= 0.2):
            raise ValueError(f'dt must be in (0, 0.2], got {dt}')
        if not all(math.isfinite(v) for v in
                   (linear_speed, encoder_yaw_rate, gyro_yaw_rate, dt,
                    gyro_variance, linear_speed_variance)):
            raise ValueError('EKF inputs must be finite')
        gyro_variance = max(1e-6, float(gyro_variance))
        linear_speed_variance = max(1e-8, float(linear_speed_variance))

        old_yaw = float(self.state[2])
        corrected_gyro_rate = float(gyro_yaw_rate) - float(self.state[3])
        midpoint_yaw = old_yaw + 0.5 * corrected_gyro_rate * dt
        self.state[0] += linear_speed * math.cos(midpoint_yaw) * dt
        self.state[1] += linear_speed * math.sin(midpoint_yaw) * dt
        self.state[2] = wrap(old_yaw + corrected_gyro_rate * dt)

        f = np.eye(4, dtype=float)
        f[0, 2] = -linear_speed * math.sin(midpoint_yaw) * dt
        f[0, 3] = 0.5 * linear_speed * math.sin(midpoint_yaw) * dt * dt
        f[1, 2] = linear_speed * math.cos(midpoint_yaw) * dt
        f[1, 3] = -0.5 * linear_speed * math.cos(midpoint_yaw) * dt * dt
        f[2, 3] = -dt
        q = np.diag([
            linear_speed_variance * dt * dt + 1e-9,
            linear_speed_variance * dt * dt + 1e-9,
            gyro_variance * dt * dt + 1e-9,
            self.bias_random_walk * dt + 1e-12,
        ])
        self.P = f @ self.P @ f.T + q

        wheel_yaw_measurement = old_yaw + encoder_yaw_rate * dt
        innovation = wrap(wheel_yaw_measurement - float(self.state[2]))
        innovation_rate = abs(innovation) / dt
        enc_var = (self.encoder_yaw_noise_std ** 2
                   + self.slip_adaptation_gain * innovation_rate ** 2) * dt * dt
        enc_var = max(1e-8, enc_var)
        h = np.array([0.0, 0.0, 1.0, 0.0], dtype=float)
        ph = self.P @ h
        innovation_var = float(h @ ph + enc_var)
        gain = ph / innovation_var
        if innovation_rate > self.bias_adaptation_threshold:
            gain[3] = 0.0
        self.state += gain * innovation
        self.state[2] = wrap(float(self.state[2]))

        identity_minus_kh = np.eye(4) - np.outer(gain, h)
        self.P = identity_minus_kh @ self.P @ identity_minus_kh.T + np.outer(gain, gain) * enc_var
        self.P = 0.5 * (self.P + self.P.T)
        yaw_rate = wrap(float(self.state[2]) - old_yaw) / dt
        return {
            'yaw_rate': yaw_rate,
            'innovation_rad': innovation,
            'innovation_rate_radps': innovation / dt,
            'encoder_yaw_variance': enc_var,
            'gyro_bias_radps': float(self.state[3]),
        }
