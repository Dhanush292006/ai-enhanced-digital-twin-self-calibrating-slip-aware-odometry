#!/usr/bin/env python3
"""Train/evaluate the GRU with whole-experiment train/validation/test splits."""
import argparse
import csv
import json
import os
import random
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import torch
from torch import nn
from torch.utils.data import DataLoader, TensorDataset

from data import FEATURE_NAMES, TARGET_NAMES, load_experiment, make_windows
from slip_gru import SlipGRU


def regression_metrics(actual, predicted):
    delta = predicted - actual
    return {
        'mae': float(np.mean(np.abs(delta))),
        'rmse': float(np.sqrt(np.mean(delta ** 2))),
    }


def classification(actual, predicted, threshold=0.2):
    true = np.abs(actual) >= threshold
    pred = np.abs(predicted) >= threshold
    tp = int(np.sum(true & pred))
    fp = int(np.sum(~true & pred))
    fn = int(np.sum(true & ~pred))
    precision = tp / (tp + fp) if tp + fp else 0.0
    recall = tp / (tp + fn) if tp + fn else 0.0
    f1 = 2 * precision * recall / (precision + recall) if precision + recall else 0.0
    return {'threshold_abs_slip': threshold, 'positive_support': int(np.sum(true)),
            'negative_support': int(np.sum(~true)), 'precision': precision,
            'recall': recall, 'f1': f1, 'tp': tp, 'fp': fp, 'fn': fn}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    project_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser.add_argument('--data-dir', '--raw-dir', dest='data_dir',
                        default=os.path.join(project_root, 'data', 'processed'),
                        help='processed experiment CSV directory (legacy --raw-dir alias is accepted)')
    parser.add_argument('--train-id', action='append', required=True,
                        help='training experiment ID; repeat to combine complete runs')
    parser.add_argument('--validation-id', required=True)
    parser.add_argument('--test-id', required=True)
    parser.add_argument('--output-dir', default=os.path.join(project_root, 'data', 'models'))
    parser.add_argument('--epochs', type=int, default=20)
    parser.add_argument('--batch-size', type=int, default=32)
    parser.add_argument('--sequence-length', type=int, default=50)
    parser.add_argument('--learning-rate', type=float, default=1e-3)
    parser.add_argument('--seed', type=int, default=17)
    parser.add_argument('--device', choices=('auto', 'cpu', 'cuda'), default='auto')
    parser.add_argument('--slip-threshold', type=float, default=0.2)
    args = parser.parse_args()

    train_ids = args.train_id
    ids = train_ids + [args.validation_id, args.test_id]
    if len(set(ids)) != len(ids):
        raise ValueError('Every train, validation, and test experiment ID must be distinct')
    paths = [os.path.join(args.data_dir, exp_id + '.csv') for exp_id in ids]
    if any(not os.path.isfile(path) for path in paths):
        raise FileNotFoundError('Missing CSV for one or more experiment IDs: ' + ', '.join(paths))

    random.seed(args.seed)
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)
    torch.set_num_threads(1)
    if args.device == 'cuda' and not torch.cuda.is_available():
        raise RuntimeError('CUDA requested but not available')
    device = torch.device('cuda' if args.device == 'cuda' or
                          (args.device == 'auto' and torch.cuda.is_available()) else 'cpu')

    experiments = [load_experiment(path) for path in paths]
    for exp, requested_id in zip(experiments, ids):
        if exp['experiment_id'] != requested_id:
            raise ValueError(f'CSV ID mismatch: requested {requested_id}, found {exp["experiment_id"]}')
    train_experiments = experiments[:len(train_ids)]
    val_experiment = experiments[-2]
    test_experiment = experiments[-1]
    train_windows = [make_windows(exp, args.sequence_length) for exp in train_experiments]
    val = make_windows(val_experiment, args.sequence_length)
    test = make_windows(test_experiment, args.sequence_length)
    train_x = np.concatenate([windows[0] for windows in train_windows], axis=0)
    train_y = np.concatenate([windows[1] for windows in train_windows], axis=0)
    val_x, val_y = val[:2]
    test_x, test_y, test_times, test_indices = test

    training_features = np.concatenate([exp['features'] for exp in train_experiments], axis=0)
    feature_mean = training_features.mean(axis=0)
    feature_std = training_features.std(axis=0)
    feature_std[feature_std < 1e-6] = 1.0
    residual_scale = np.std(train_y[:, 2:4], axis=0)
    residual_scale[residual_scale < 0.03] = 0.03

    def scale_x(values):
        return (values - feature_mean[None, None, :]) / feature_std[None, None, :]

    def scale_y(values):
        out = values.copy()
        out[:, 2:4] /= residual_scale[None, :]
        return out

    train_x, val_x, test_x = map(scale_x, (train_x, val_x, test_x))
    train_y_scaled, val_y_scaled = scale_y(train_y), scale_y(val_y)

    train_loader = DataLoader(
        TensorDataset(torch.from_numpy(train_x), torch.from_numpy(train_y_scaled)),
        batch_size=args.batch_size, shuffle=True)
    val_tensor_x = torch.from_numpy(val_x).to(device)
    val_tensor_y = torch.from_numpy(val_y_scaled).to(device)
    model = SlipGRU(len(FEATURE_NAMES)).to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=args.learning_rate)
    loss_fn = nn.MSELoss()
    history = {'train_loss': [], 'validation_loss': []}
    best_loss, best_state, best_epoch = float('inf'), None, 0

    for epoch in range(args.epochs):
        model.train()
        train_losses = []
        for batch_x, batch_y in train_loader:
            batch_x, batch_y = batch_x.to(device), batch_y.to(device)
            optimizer.zero_grad(set_to_none=True)
            loss = loss_fn(model(batch_x), batch_y)
            loss.backward()
            optimizer.step()
            train_losses.append(float(loss.detach().cpu()))
        model.eval()
        with torch.no_grad():
            val_loss = float(loss_fn(model(val_tensor_x), val_tensor_y).cpu())
        train_loss = statistics.mean(train_losses)
        history['train_loss'].append(train_loss)
        history['validation_loss'].append(val_loss)
        if val_loss < best_loss:
            best_loss, best_epoch = val_loss, epoch + 1
            best_state = {key: value.detach().cpu().clone() for key, value in model.state_dict().items()}
        print(f'epoch={epoch + 1} train_mse={train_loss:.6f} validation_mse={val_loss:.6f}')

    model.load_state_dict(best_state)
    model.eval()
    os.makedirs(args.output_dir, exist_ok=True)
    run_tag = train_ids[0] + ('_multi' if len(train_ids) > 1 else '')
    checkpoint_path = os.path.join(args.output_dir, 'slip_gru_' + run_tag + '.pt')
    checkpoint = {
        'state_dict': model.state_dict(),
        'input_size': len(FEATURE_NAMES),
        'feature_names': FEATURE_NAMES,
        'target_names': TARGET_NAMES,
        'sequence_length': args.sequence_length,
        'hidden_sizes': [64, 32],
        'feature_mean': feature_mean.tolist(),
        'feature_std': feature_std.tolist(),
        'residual_scale': residual_scale.tolist(),
        'train_ids': train_ids, 'validation_id': args.validation_id, 'test_id': args.test_id,
        'best_epoch': best_epoch,
    }
    torch.save(checkpoint, checkpoint_path)

    with torch.no_grad():
        predicted_scaled = model(torch.from_numpy(test_x).to(device)).cpu().numpy()
    predicted = predicted_scaled.copy()
    predicted[:, 2:4] *= residual_scale[None, :]
    metrics = {
        'device': str(device), 'seed': args.seed, 'epochs_requested': args.epochs,
        'best_epoch': best_epoch, 'best_validation_mse_scaled': best_loss,
        'sequence_length': args.sequence_length,
        'split_unit': 'complete experiment ID; no windows cross experiment boundaries',
        'splits': {
            'train': {
                'experiment_ids': [exp['experiment_id'] for exp in train_experiments],
                'ground_conditions': [exp['ground_condition'] for exp in train_experiments],
                'raw_rows': sum(len(exp['rows']) for exp in train_experiments),
                'sequences': int(len(train_x)),
            },
            'validation': {
                'experiment_id': val_experiment['experiment_id'],
                'ground_condition': val_experiment['ground_condition'],
                'raw_rows': len(val_experiment['rows']),
                'sequences': int(len(val_x)),
            },
            'test': {
                'experiment_id': test_experiment['experiment_id'],
                'ground_condition': test_experiment['ground_condition'],
                'raw_rows': len(test_experiment['rows']),
                'sequences': int(len(test_x)),
            },
        },
        'targets': {}, 'zero_slip_baseline': {},
        'checkpoint': os.path.abspath(checkpoint_path),
        'limitations': 'Single validation and test run; report is an initial pipeline check, not a generalization claim.',
    }
    for index, name in enumerate(TARGET_NAMES):
        actual, estimate = test_y[:, index], predicted[:, index]
        metrics['targets'][name] = regression_metrics(actual, estimate)
        if index < 2:
            metrics['zero_slip_baseline'][name] = regression_metrics(actual, np.zeros_like(actual))
            metrics['zero_slip_baseline'][name]['classification_at_slip_threshold'] = classification(
                actual, np.zeros_like(actual), args.slip_threshold)
        if index < 2:
            metrics['targets'][name]['classification_at_slip_threshold'] = classification(
                actual, estimate, args.slip_threshold)

    result_path = os.path.join(args.output_dir, 'slip_gru_' + run_tag + '_results.json')
    with open(result_path, 'w') as f:
        json.dump(metrics, f, indent=2)
    prediction_path = os.path.join(args.output_dir, 'slip_gru_' + run_tag + '_test_predictions.csv')
    fields = ['experiment_id', 'sim_time']
    fields += [f'actual_{name}' for name in TARGET_NAMES]
    fields += [f'predicted_{name}' for name in TARGET_NAMES]
    with open(prediction_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for n, (time_s, index) in enumerate(zip(test_times, test_indices)):
            row = {'experiment_id': args.test_id, 'sim_time': time_s}
            for j, name in enumerate(TARGET_NAMES):
                row[f'actual_{name}'] = float(test_y[n, j])
                row[f'predicted_{name}'] = float(predicted[n, j])
            writer.writerow(row)

    fig, ax = plt.subplots(figsize=(9, 4.5))
    ax.plot(range(1, args.epochs + 1), history['train_loss'], label='Train')
    ax.plot(range(1, args.epochs + 1), history['validation_loss'], label='Validation')
    ax.axvline(best_epoch, color='black', linestyle='--', linewidth=0.8, label='Best validation epoch')
    ax.set(title='GRU training loss', xlabel='epoch', ylabel='scaled multi-output MSE')
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    loss_plot = os.path.join(args.output_dir, 'slip_gru_' + run_tag + '_loss.png')
    fig.savefig(loss_plot, dpi=160)
    print(json.dumps(metrics, indent=2))
    print(f'checkpoint={checkpoint_path}')
    print(f'predictions={prediction_path}')
    print(f'loss_plot={loss_plot}')
    fig, ax = plt.subplots(figsize=(10, 4.5))
    ax.plot(test_times, test_y[:, 0], label='Left actual', linewidth=1.5)
    ax.plot(test_times, predicted[:, 0], label='Left predicted', linestyle='--')
    ax.plot(test_times, test_y[:, 1], label='Right actual', linewidth=1.5)
    ax.plot(test_times, predicted[:, 1], label='Right predicted', linestyle='--')
    ax.set(title='Held-out experiment slip prediction', xlabel='simulation time (s)', ylabel='symmetric slip ratio')
    ax.set_ylim(-1.05, 1.05)
    ax.grid(True, alpha=0.3)
    ax.legend(ncol=2)
    fig.tight_layout()
    slip_plot = os.path.join(args.output_dir, 'slip_gru_' + run_tag + '_test_slip.png')
    fig.savefig(slip_plot, dpi=160)
    print(f'test_slip_plot={slip_plot}')
    print(f'results={result_path}')


if __name__ == '__main__':
    main()
