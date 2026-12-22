#!/usr/bin/env python3
"""Create immutable processed experiment CSVs with corrected bounded slip labels."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def finite(value):
    try:
        value = float(value)
        return value if value == value and abs(value) != float('inf') else None
    except (TypeError, ValueError):
        return None


def prepare_one(experiment_id, raw_dir, output_dir, slip_floor):
    raw_path = raw_dir / f'{experiment_id}.csv'
    if not raw_path.is_file():
        raise FileNotFoundError(raw_path)
    with raw_path.open(newline='') as f:
        rows = list(csv.DictReader(f))
        fields = list(rows[0].keys()) if rows else []
    if not rows:
        raise ValueError(f'No rows in {raw_path}')
    out_fields = list(fields)
    for side in ('left', 'right'):
        for field in (f'{side}_slip_ratio_bounded', f'{side}_motion_residual_mps'):
            if field not in out_fields:
                out_fields.append(field)
    output_dir.mkdir(parents=True, exist_ok=True)
    processed_path = output_dir / f'{experiment_id}.csv'
    valid_labels = {'left': 0, 'right': 0}
    with processed_path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=out_fields)
        writer.writeheader()
        for original in rows:
            row = dict(original)
            for side in ('left', 'right'):
                tread = finite(row.get(f'{side}_tread_mps'))
                ground = finite(row.get(f'{side}_ground_mps'))
                if tread is None or ground is None:
                    row[f'{side}_slip_ratio_bounded'] = ''
                    row[f'{side}_motion_residual_mps'] = ''
                    continue
                denominator = max(abs(tread) + abs(ground), slip_floor)
                row[f'{side}_slip_ratio_bounded'] = (tread - ground) / denominator
                row[f'{side}_motion_residual_mps'] = tread - ground
                valid_labels[side] += 1
            writer.writerow(row)
    digest = hashlib.sha256(raw_path.read_bytes()).hexdigest()
    meta = {
        'experiment_id': experiment_id,
        'source_csv': str(raw_path.resolve()),
        'source_sha256': digest,
        'processed_csv': str(processed_path.resolve()),
        'rows': len(rows),
        'label_valid_rows': valid_labels,
        'label_formula': '(wheel tread speed - wheel-center ground speed) / max(abs(tread speed) + abs(ground speed), slip floor)',
        'slip_floor_mps': slip_floor,
        'ground_truth_role': 'offline label generation only; no ground-truth columns are input features',
    }
    (output_dir / f'{experiment_id}.json').write_text(json.dumps(meta, indent=2) + '\n')
    print(f'{experiment_id}: rows={len(rows)} processed={processed_path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--raw-dir', default=str(Path.home() / 'odometry_research/data/raw'))
    parser.add_argument('--output-dir', default=str(Path.home() / 'odometry_research/data/processed'))
    parser.add_argument('--experiment-id', action='append', required=True)
    parser.add_argument('--slip-floor', type=float, default=0.03)
    args = parser.parse_args()
    if args.slip_floor <= 0.0:
        parser.error('--slip-floor must be positive')
    raw_dir, output_dir = Path(args.raw_dir), Path(args.output_dir)
    if len(set(args.experiment_id)) != len(args.experiment_id):
        parser.error('experiment IDs must be unique')
    for experiment_id in args.experiment_id:
        prepare_one(experiment_id, raw_dir, output_dir, args.slip_floor)


if __name__ == '__main__':
    main()
