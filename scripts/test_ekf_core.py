#!/usr/bin/env python3
"""Deterministic numerical checks for the encoder/IMU EKF core."""
import math
import numpy as np

from research_estimation.ekf_core import KinematicImuEKF


def assert_covariance(filter_state):
    eig = np.linalg.eigvalsh(filter_state.P)
    assert np.all(np.isfinite(eig)) and eig.min() >= -1e-10, eig


def main():
    straight = KinematicImuEKF()
    for _ in range(100):
        straight.step(0.2, 0.0, 0.0, 0.02, gyro_variance=1e-4)
    assert abs(straight.state[0] - 0.4) < 1e-6
    assert abs(straight.state[1]) < 1e-6
    assert abs(straight.state[2]) < 1e-6
    assert_covariance(straight)

    turn = KinematicImuEKF()
    for _ in range(200):
        turn.step(0.0, 0.5, 0.52, 0.02, gyro_variance=1e-4)
    assert abs(turn.state[2] - 2.0) < 0.01
    assert abs(turn.state[3] - 0.02) < 0.005
    assert_covariance(turn)

    slipping = KinematicImuEKF()
    for _ in range(100):
        diag = slipping.step(0.2, 0.9, 0.5, 0.02, gyro_variance=1e-4)
    assert abs(slipping.state[3]) < 1e-9, slipping.state
    assert abs(diag['yaw_rate'] - 0.5) < 0.12, diag
    assert diag['encoder_yaw_variance'] > 1e-5, diag
    assert_covariance(slipping)
    print('EKF core checks passed: straight integration, gyro-bias convergence, slip gating, PSD covariance')


if __name__ == '__main__':
    main()
