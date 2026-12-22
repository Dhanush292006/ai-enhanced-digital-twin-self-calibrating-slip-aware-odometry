# Processed experiment datasets

These CSVs are generated from immutable files in data/raw/ by scripts/ml/prepare_dataset.py. Each JSON sidecar records the source CSV SHA-256 and label settings.

The training targets are left_slip_ratio_bounded and right_slip_ratio_bounded. They use:

~~~
(tread speed - wheel-center ground speed) / max(abs(tread speed) + abs(wheel-center ground speed), slip_floor)
~~~

The default slip floor is 0.03 m/s. Missing source velocities remain blank; they are not converted to zero. Legacy *_slip_ratio_symmetric columns from the original raw recordings use a different denominator and are ignored by the trainer.

Regenerate one dataset with:

~~~
python3 scripts/ml/prepare_dataset.py \\
  --raw-dir data/raw \\
  --output-dir data/processed \\
  --experiment-id 20261217T154230Z_4c171c0f
~~~
