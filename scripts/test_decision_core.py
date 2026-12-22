#!/usr/bin/env python3
"""Deterministic checks for the rule-based calibration decision core."""
import json
from research_estimation.decision_core import evaluate_decision


def run(residuals, current=0.01, ekf=0.01, imu_fresh=True, wheel_fresh=True,
        residual_fresh=True, command_fresh=True, confidence=0.9):
    excitation=[(0.2,0.0,4.0,4.0)]*25 + [(0.2,0.4,2.0,6.0)]*25
    return evaluate_decision(residuals, excitation, current, ekf, confidence,
                             0.005, 4e-6, imu_fresh, wheel_fresh,
                             residual_fresh, command_fresh, 2.0, 6.0)


def main():
    stable=run([0.01]*25)
    assert stable['sensor_reliable'] and stable['sufficient_excitation']
    assert stable['residual_stable'] and stable['calibration_update_allowed']
    assert 0.0 <= stable['calibration_confidence'] <= 1.0

    slip=run([0.01]*24+[0.2], current=0.2, ekf=0.2)
    assert slip['slip_suspected'] and slip['compensation_requested']
    assert slip['observation_rejected'] and not slip['calibration_update_allowed']

    persistent=run([0.07]*25, current=0.07)
    assert persistent['persistent_model_mismatch_suspected']
    assert persistent['calibration_update_allowed']

    stale=run([0.01]*25, imu_fresh=False)
    assert not stale['sensor_reliable'] and stale['observation_rejected']
    no_excitation=evaluate_decision([0.01]*25, [(0.2,0.0,4.0,4.0)]*50,
                                   0.01,0.01,0.9,0.005,4e-6,
                                   True,True,True,True,4.0,4.0)
    assert not no_excitation['sufficient_excitation']
    assert not no_excitation['calibration_update_allowed']
    assert no_excitation['calibration_confidence'] == 0.0
    stale_command=run([0.01]*25, command_fresh=False)
    assert stale_command['sensor_reliable']
    assert stale_command['observation_rejected']
    assert not stale_command['calibration_update_allowed']
    early=evaluate_decision([], [], None, None, None, None, None,
                            False, False, False, False, 0.0, 0.0)
    json.dumps(early, allow_nan=False)
    assert early['mean_abs_residual'] is None
    print('Decision manager checks passed: stable gate, transient slip rejection, persistent mismatch cue, stale sensor/command rejection, excitation gate')


if __name__ == '__main__':
    main()
