"""CSV loading and trajectory-isolated sequence construction for slip learning."""
import csv
import math

import numpy as np

FEATURE_NAMES = [
    'left_wheel_radps', 'right_wheel_radps',
    'imu_ax', 'imu_ay', 'imu_az', 'imu_wx', 'imu_wy', 'imu_wz',
    'command_vx', 'command_wz',
    'twin_left_predicted_mps', 'twin_right_predicted_mps',
    'twin_omega_wheel', 'twin_imu_wz', 'twin_yaw_rate_residual', 'twin_confidence',
]
TARGET_NAMES = [
    'left_slip_ratio_bounded', 'right_slip_ratio_bounded',
    'left_motion_residual_mps', 'right_motion_residual_mps',
]


def finite(value):
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (ValueError, TypeError):
        return None


def feature_matrix(rows):
    x_columns = []
    for feature in FEATURE_NAMES:
        values = [finite(row.get(feature)) for row in rows]
        last = 0.0
        filled = []
        for value in values:
            if value is not None:
                last = value
            filled.append(last)
        x_columns.append(filled)
    return np.asarray(x_columns, dtype=np.float32).T


def load_feature_only(path):
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f'No rows found in {path}')
    return {
        'experiment_id': rows[0].get('experiment_id', ''),
        'features': feature_matrix(rows),
        'times': np.asarray([finite(row.get('sim_time')) or 0.0 for row in rows], dtype=np.float64),
        'rows': rows, 'path': path,
    }


def load_experiment(path, slip_floor=0.03):
    experiment = load_feature_only(path)
    rows = experiment['rows']
    y = np.zeros((len(rows), len(TARGET_NAMES)), dtype=np.float32)
    valid = np.zeros(len(rows), dtype=bool)
    for i, row in enumerate(rows):
        for side, target_index in (('left', 0), ('right', 1)):
            tread = finite(row.get(f'{side}_tread_mps'))
            ground = finite(row.get(f'{side}_ground_mps'))
            if tread is None or ground is None:
                continue
            slip = finite(row.get(f'{side}_slip_ratio_bounded'))
            if slip is None:
                slip = (tread - ground) / max(abs(tread) + abs(ground), slip_floor)
            y[i, target_index] = slip
            y[i, target_index + 2] = tread - ground
        valid[i] = all(finite(row.get(f'{side}_tread_mps')) is not None and
                       finite(row.get(f'{side}_ground_mps')) is not None
                       for side in ('left', 'right'))
    experiment.update({
        'name': rows[0].get('experiment_name', ''),
        'ground_condition': rows[0].get('ground_condition', ''),
        'targets': y, 'valid': valid,
    })
    return experiment


def make_windows(experiment, sequence_length):
    x, y, valid = experiment['features'], experiment['targets'], experiment['valid']
    sequences, targets, times, indices = [], [], [], []
    for end in range(sequence_length - 1, len(x)):
        if not valid[end]:
            continue
        sequences.append(x[end - sequence_length + 1:end + 1])
        targets.append(y[end])
        times.append(experiment['times'][end])
        indices.append(end)
    if not sequences:
        raise ValueError(f'Experiment {experiment["experiment_id"]} has no valid sequences')
    return (np.asarray(sequences, dtype=np.float32),
            np.asarray(targets, dtype=np.float32),
            np.asarray(times, dtype=np.float64),
            np.asarray(indices, dtype=np.int64))



def make_inference_windows(experiment, sequence_length):
    x = experiment['features']
    if len(x) < sequence_length:
        raise ValueError(f'Need at least {sequence_length} rows for inference; got {len(x)}')
    sequences, times, indices = [], [], []
    for end in range(sequence_length - 1, len(x)):
        sequences.append(x[end - sequence_length + 1:end + 1])
        times.append(experiment['times'][end])
        indices.append(end)
    return (np.asarray(sequences, dtype=np.float32),
            np.asarray(times, dtype=np.float64),
            np.asarray(indices, dtype=np.int64))
