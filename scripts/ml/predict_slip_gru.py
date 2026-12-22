#!/usr/bin/env python3
"""Run a trained GRU over one raw experiment without using ground truth as input."""
import argparse
import csv
import os

import numpy as np
import torch

from data import load_feature_only, make_inference_windows
from slip_gru import SlipGRU


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--csv', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--device', choices=('auto', 'cpu', 'cuda'), default='auto')
    args = parser.parse_args()
    checkpoint = torch.load(args.checkpoint, map_location='cpu', weights_only=False)
    if args.device == 'cuda' and not torch.cuda.is_available():
        raise RuntimeError('CUDA requested but not available')
    device = torch.device('cuda' if args.device == 'cuda' or
                          (args.device == 'auto' and torch.cuda.is_available()) else 'cpu')
    experiment = load_feature_only(args.csv)
    length = checkpoint['sequence_length']
    x, times, indices = make_inference_windows(experiment, length)
    mean = np.asarray(checkpoint['feature_mean'], dtype=np.float32)
    std = np.asarray(checkpoint['feature_std'], dtype=np.float32)
    x = (x - mean[None, None, :]) / std[None, None, :]
    model = SlipGRU(checkpoint['input_size']).to(device)
    model.load_state_dict(checkpoint['state_dict'])
    model.eval()
    with torch.no_grad():
        prediction = model(torch.from_numpy(x).to(device)).cpu().numpy()
    scale = np.asarray(checkpoint['residual_scale'], dtype=np.float32)
    prediction[:, 2:4] *= scale[None, :]
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    fields = ['experiment_id', 'sim_time', 'predicted_left_slip_ratio',
              'predicted_right_slip_ratio', 'predicted_left_motion_residual_mps',
              'predicted_right_motion_residual_mps']
    with open(args.output, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for row, time_s, values in zip(indices, times, prediction):
            writer.writerow({
                'experiment_id': experiment['experiment_id'], 'sim_time': time_s,
                'predicted_left_slip_ratio': float(values[0]),
                'predicted_right_slip_ratio': float(values[1]),
                'predicted_left_motion_residual_mps': float(values[2]),
                'predicted_right_motion_residual_mps': float(values[3]),
            })
    print(f'predictions={args.output} samples={len(prediction)} device={device}')


if __name__ == '__main__':
    main()
