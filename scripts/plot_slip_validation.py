#!/usr/bin/env python3
"""Plot recorded wheel-ground motion from the Stage 1 normal/low friction runs."""
import csv
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'data' / 'validation'
fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True, constrained_layout=True)
for filename, label, color in [
    ('normal_friction.csv', 'Normal floor (mu=10)', '#2166ac'),
    ('low_friction.csv', 'Low-friction floor (mu=0.02)', '#b35806'),
]:
    with (DATA / filename).open(newline='') as stream:
        rows = [row for row in csv.DictReader(stream) if float(row['time_from_probe_s']) <= 5.0]
    t = [float(row['time_from_probe_s']) for row in rows]
    for side, style in [('left', '-'), ('right', '--')]:
        axes[0].plot(t, [float(row[f'{side}_tread_mps']) for row in rows], color=color, linestyle=style, label=f'{label}: {side} tread')
        axes[0].plot(t, [float(row[f'{side}_ground_mps']) for row in rows], color=color, linestyle=':', alpha=0.75, label=f'{label}: {side} ground')
        slip = [float(row[f'{side}_slip_ratio']) if abs(float(row[f'{side}_tread_mps'])) >= 0.15 else float('nan') for row in rows]
        axes[1].plot(t, slip, color=color, linestyle=style, label=f'{label}: {side}')
axes[0].set_ylabel('Longitudinal speed (m/s)')
axes[0].legend(ncol=2, fontsize=8)
axes[0].grid(True, alpha=0.25)
axes[1].set_xlabel('Time from synchronized probe start (s)')
axes[1].set_ylabel('Absolute slip ratio')
axes[1].set_ylim(bottom=0)
axes[1].legend(ncol=2, fontsize=8)
axes[1].grid(True, alpha=0.25)
fig.suptitle('Measured wheel tread speed vs independent Gazebo ground motion')
output = DATA / 'slip_validation.png'
fig.savefig(output, dpi=180)
print(output)
