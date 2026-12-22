#!/usr/bin/env python3
"""Compute start-aligned ATE, world-frame error, RPE, and measured slip labels."""
import argparse
import bisect
import csv
import json
import math
import os
import statistics


def angle_error(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def number(value):
    try:
        x = float(value)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def relative_pose(row_a, row_b, prefix):
    x0, y0, yaw0 = (row_a[f'{prefix}_{key}'] for key in ('x', 'y', 'yaw'))
    x1, y1, yaw1 = (row_b[f'{prefix}_{key}'] for key in ('x', 'y', 'yaw'))
    dx, dy = x1 - x0, y1 - y0
    c, s = math.cos(yaw0), math.sin(yaw0)
    return (c * dx + s * dy, -s * dx + c * dy, angle_error(yaw1, yaw0))


def rmse(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else None


def aligned_xy(row, method, start, yaw_shift):
    dx, dy = row[f'{method}_x'] - start[f'{method}_x'], row[f'{method}_y'] - start[f'{method}_y']
    c, s = math.cos(yaw_shift), math.sin(yaw_shift)
    return start['gt_x'] + c * dx - s * dy, start['gt_y'] + s * dx + c * dy


def evaluate(path, delta, min_wheel_rate):
    with open(path, newline='') as f:
        raw = list(csv.DictReader(f))
    rows = []
    for source in raw:
        converted = {'time': number(source.get('sim_time'))}
        for key in ('gt_x', 'gt_y', 'gt_yaw'):
            converted[f'gt_{key[3:]}'] = number(source.get(key))
        for method in ('encoder', 'fused', 'ekf', 'visual', 'digital_twin'):
            for key in ('x', 'y', 'yaw'):
                converted[f'{method}_{key}'] = number(source.get(f'odom_{method}_{key}'))
        if converted['time'] is not None and all(converted[f'gt_{k}'] is not None for k in ('x', 'y', 'yaw')):
            rows.append(converted)
    rows.sort(key=lambda r: r['time'])
    if len(rows) < 3:
        raise ValueError(f'Need at least 3 valid ground-truth rows; got {len(rows)}')
    times = [r['time'] for r in rows]
    results = {
        'input_csv': os.path.abspath(path), 'samples': len(rows),
        'duration_seconds': times[-1] - times[0],
        'rpe_horizon_seconds': delta,
        'trajectory_alignment': 'SE(2) initial-pose alignment; world-frame errors are reported separately',
        'methods': {}, 'slip_labels': {},
    }

    for side in ('left', 'right'):
        symmetric, tread_normalized = [], []
        for source in raw:
            rate = number(source.get(f'{side}_wheel_radps'))
            tread = number(source.get(f'{side}_tread_mps'))
            ground = number(source.get(f'{side}_ground_mps'))
            if rate is None or abs(rate) < min_wheel_rate:
                continue
            bounded = number(source.get(f'{side}_slip_ratio_bounded'))
            if bounded is None and tread is not None and ground is not None:
                bounded = (tread - ground) / max(abs(tread) + abs(ground), 0.03)
            legacy = number(source.get(f'{side}_slip_ratio'))
            if bounded is not None:
                symmetric.append(bounded)
            if legacy is not None:
                tread_normalized.append(legacy)
        results['slip_labels'][side] = {
            'definition': '(tread speed - ground speed) / max(abs(tread) + abs(ground), slip floor); bounded to [-1, 1]',
            'min_abs_wheel_rate_radps': min_wheel_rate,
            'valid_samples': len(symmetric),
            'mean_signed_slip_ratio': statistics.mean(symmetric) if symmetric else None,
            'mean_abs_slip_ratio': statistics.mean(abs(x) for x in symmetric) if symmetric else None,
            'peak_abs_slip_ratio': max((abs(x) for x in symmetric), default=None),
        }
        results.setdefault('slip_labels_tread_normalized', {})[side] = {
            'definition': '(tread speed - ground speed) / max(abs(tread), slip floor)',
            'valid_samples': len(tread_normalized),
            'mean_abs_slip_ratio': statistics.mean(abs(x) for x in tread_normalized) if tread_normalized else None,
            'peak_abs_slip_ratio': max((abs(x) for x in tread_normalized), default=None),
        }

    for method in ('encoder', 'fused', 'ekf', 'visual', 'digital_twin'):
        paired = [r for r in rows if all(r[f'{method}_{k}'] is not None for k in ('x', 'y', 'yaw'))]
        if len(paired) < 3:
            results['methods'][method] = {'samples': len(paired), 'status': 'insufficient odometry samples'}
            continue
        start = paired[0]
        yaw_shift = angle_error(start['gt_yaw'], start[f'{method}_yaw'])
        aligned_positions = [aligned_xy(r, method, start, yaw_shift) for r in paired]
        aligned_position_errors = [
            math.hypot(x - r['gt_x'], y - r['gt_y'])
            for r, (x, y) in zip(paired, aligned_positions)
        ]
        world_position_errors = [
            math.hypot(r[f'{method}_x'] - r['gt_x'], r[f'{method}_y'] - r['gt_y'])
            for r in paired
        ]
        aligned_orientation_errors = [
            angle_error(r[f'{method}_yaw'] + yaw_shift, r['gt_yaw']) for r in paired
        ]
        world_orientation_errors = [
            angle_error(r[f'{method}_yaw'], r['gt_yaw']) for r in paired
        ]
        initial_error = world_position_errors[0]
        rpe_translation, rpe_rotation = [], []
        for a in paired:
            target = a['time'] + delta
            j = bisect.bisect_left(times, target)
            candidates = [
                k for k in (j - 1, j)
                if 0 <= k < len(rows) and rows[k]['time'] > a['time']
                and abs(rows[k]['time'] - target) <= 0.05
            ]
            if not candidates:
                continue
            b = rows[min(candidates, key=lambda k: abs(rows[k]['time'] - target))]
            if any(a[f'{method}_{key}'] is None or b[f'{method}_{key}'] is None for key in ('x', 'y', 'yaw')):
                continue
            gt_rel = relative_pose(a, b, 'gt')
            est_rel = relative_pose(a, b, method)
            rpe_translation.append(math.hypot(est_rel[0] - gt_rel[0], est_rel[1] - gt_rel[1]))
            rpe_rotation.append(angle_error(est_rel[2], gt_rel[2]))
        aligned_yaw_rmse = rmse(aligned_orientation_errors)
        world_yaw_rmse = rmse(world_orientation_errors)
        results['methods'][method] = {
            'samples': len(paired),
            'initial_position_error_m': initial_error,
            'ate_rmse_m': rmse(aligned_position_errors),
            'world_frame_position_rmse_m': rmse(world_position_errors),
            'aligned_position_error_mean_m': statistics.mean(aligned_position_errors),
            'aligned_position_error_max_m': max(aligned_position_errors),
            'orientation_rmse_rad': aligned_yaw_rmse,
            'orientation_rmse_deg': math.degrees(aligned_yaw_rmse),
            'world_frame_orientation_rmse_rad': world_yaw_rmse,
            f'rpe_translation_rmse_{delta:g}s_m': rmse(rpe_translation),
            f'rpe_rotation_rmse_{delta:g}s_rad': rmse(rpe_rotation),
            f'rpe_pairs_{delta:g}s': len(rpe_translation),
        }
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', help='CSV written by record_trajectory.py')
    parser.add_argument('--rpe-horizon', type=float, default=1.0)
    parser.add_argument('--min-wheel-rate', type=float, default=0.2,
                        help='Exclude near-zero wheel rates from the slip summary')
    parser.add_argument('--json', default='')
    parser.add_argument('--plot', default='')
    parser.add_argument('--slip-plot', default='', help='Save a ground-truth-derived left/right slip timeline')
    args = parser.parse_args()
    result = evaluate(args.csv, args.rpe_horizon, args.min_wheel_rate)
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(result, f, indent=2)
    print(json.dumps(result, indent=2))
    if args.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        with open(args.csv, newline='') as f:
            raw = list(csv.DictReader(f))
        fig, (trajectory_ax, error_ax) = plt.subplots(1, 2, figsize=(12, 5))
        truth = [(number(row.get('gt_x')), number(row.get('gt_y'))) for row in raw]
        truth = [(x, y) for x, y in truth if x is not None and y is not None]
        trajectory_ax.plot([p[0] for p in truth], [p[1] for p in truth],
                           label='Ground truth', linewidth=2)
        for method in ('encoder', 'fused', 'ekf', 'visual', 'digital_twin'):
            paired = []
            for row in raw:
                values = [number(row.get(f'gt_{k}')) for k in ('x', 'y')]
                est = [number(row.get(f'odom_{method}_{k}')) for k in ('x', 'y')]
                yaw = number(row.get(f'odom_{method}_yaw'))
                gyaw = number(row.get('gt_yaw'))
                t = number(row.get('sim_time'))
                if t is not None and all(x is not None for x in values + est) and yaw is not None and gyaw is not None:
                    paired.append({'time': t, 'gt_x': values[0], 'gt_y': values[1], 'gt_yaw': gyaw,
                                   f'{method}_x': est[0], f'{method}_y': est[1], f'{method}_yaw': yaw})
            if len(paired) < 2:
                continue
            start = paired[0]
            shift = angle_error(start['gt_yaw'], start[f'{method}_yaw'])
            aligned = [aligned_xy(row, method, start, shift) for row in paired]
            trajectory_ax.plot([p[0] for p in aligned], [p[1] for p in aligned],
                               label=method.replace('_', ' ').title())
            errors = [math.hypot(x-row['gt_x'], y-row['gt_y'])
                      for row, (x, y) in zip(paired, aligned)]
            error_ax.plot([row['time'] for row in paired], errors,
                          label=method.replace('_', ' ').title())
        trajectory_ax.set(title='Start-aligned trajectories', xlabel='x (m)', ylabel='y (m)')
        trajectory_ax.axis('equal')
        trajectory_ax.grid(True, alpha=0.3)
        trajectory_ax.legend()
        error_ax.set(title='Start-aligned position error', xlabel='simulation time (s)', ylabel='error (m)')
        error_ax.grid(True, alpha=0.3)
        error_ax.legend()
        fig.tight_layout()
        fig.savefig(args.plot, dpi=160)
        print(f'plot={args.plot}')
    if args.slip_plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        with open(args.csv, newline='') as f:
            raw = list(csv.DictReader(f))
        fig, ax = plt.subplots(figsize=(10, 4.5))
        for side in ('left', 'right'):
            samples = []
            for row in raw:
                t = number(row.get('sim_time'))
                rate = number(row.get(f'{side}_wheel_radps'))
                slip = number(row.get(f'{side}_slip_ratio_bounded'))
                if slip is None:
                    tread = number(row.get(f'{side}_tread_mps'))
                    ground = number(row.get(f'{side}_ground_mps'))
                    if tread is not None and ground is not None:
                        slip = (tread - ground) / max(abs(tread) + abs(ground), 0.03)
                if t is not None and rate is not None and abs(rate) >= args.min_wheel_rate and slip is not None:
                    samples.append((t, slip))
            if samples:
                ax.plot([v[0] for v in samples], [v[1] for v in samples],
                        label=f'{side.title()} wheel ground-truth label')
        ax.axhline(0.0, color='black', linewidth=0.8, alpha=0.5)
        ax.set(title='Ground-truth-derived wheel slip ratio', xlabel='simulation time (s)',
               ylabel='bounded symmetric slip ratio')
        ax.set_ylim(-1.05, 1.05)
        ax.grid(True, alpha=0.3)
        ax.legend()
        fig.tight_layout()
        fig.savefig(args.slip_plot, dpi=160)
        print(f'slip_plot={args.slip_plot}')


if __name__ == '__main__':
    main()
