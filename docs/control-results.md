# Milestone 5 control and CPU results

## Reproduce the controlled runs

The model and law are in [control.md](control.md). These runs use 1 kg, 1 m links with COM offsets `0.5 m`, COM inertias `1/12 kg·m²`, gravity `9.81 m/s²`, and viscous damping `0.02 kg·m²/s` at each joint. Initial state is `(q1,q2,w1,w2)=(0,0,0,0)`. Both runs use RK4, `dt=0.005 s`, 400 steps, gains `(kp1,kp2,kd1,kd2)=(20,20,5,5)` in the units in the control contract, and reference offsets `(0.2,-0.1) rad`, amplitudes `(0.1,0.08) rad`, and angular frequency `2 rad/s`. Only the torque limits differ.

```sh
python3 scripts/control_experiments.py ./build-review/controlled_two_link
ctest --test-dir build-review -R 'control_tests|control_cli_test|control_experiment' --output-on-failure
```

The experiment script calls the CLI for limits `(100,100) N·m` and `(0.5,0.3) N·m`, parses every output row, prints JSON, and exits nonzero if the tighter limits fail to bind or if overall tracking error does not increase. The CTest experiment check reruns each trajectory twice and checks exact repeated values, reference errors, torque bounds, row count, and end time. The CLI's complete argument order and CSV columns are specified in [control.md](control.md).

| Metric | Generous limits | Tight limits |
| --- | ---: | ---: |
| Angle RMSE across both joints, excluding initial row (rad) | 0.08797992903508119 | 0.14737697690859836 |
| Maximum applied `|tau1|` (N·m) | 5.0 | 0.5 |
| Maximum applied `|tau2|` (N·m) | 1.3160890020127298 | 0.3 |
| Fraction of rows at joint 1 limit | 0 | 1.0 |
| Fraction of rows at joint 2 limit | 0 | 0.14713216957605985 |
| Final `|e1|` (rad) | 0.08785897361755782 | 0.08038607768932751 |
| Final `|e2|` (rad) | 0.0012153676651400214 | 0.02580254681093147 |

The generous-limit run never reaches its limits, while the tight-limit run spends every reported row at the joint 1 limit and about 14.7% at the joint 2 limit. Overall angle RMSE is lower with generous limits, although the tight-limit run has a smaller *single final* shoulder error; that final sample alone does not describe tracking over two seconds. These are simulated tracking results for one gain/reference choice, not a stability or optimal-control guarantee.
