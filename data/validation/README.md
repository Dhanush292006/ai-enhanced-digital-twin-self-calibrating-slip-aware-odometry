# Stage 1 validation recordings

These CSVs came from `scripts/slip_probe.py` while Gazebo published named model poses independently of wheel odometry. The probe compared wheel-joint angular velocity with chassis motion projected at each wheel center. Commands were `0.6 m/s` for 5 s; the motor dynamics node applied an 8 rad/s² wheel acceleration bound.

- `normal_friction.csv`: plane and wheel contact friction `mu=10`.
- `low_friction.csv`: plane `mu=0.02`, wheel contact `mu=10`.
- `asymmetric_*_exploratory.csv`: split-contact attempts. Measured left/right difference was negligible, so these are not evidence of asymmetric slip.

The recordings preserve startup, steady motion, and stopping samples. They are simulator measurements, not physical robot results.
