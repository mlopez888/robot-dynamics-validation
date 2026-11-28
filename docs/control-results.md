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

## CPU benchmark

The measured machine was a MacBook Air (Mac14,2), Apple M2, 8 CPU cores, 24 GB memory, macOS 15.0.1, arm64. Compiler: AppleClang 16.0.0. The build was CMake `Release`. This machine's Command Line Tools required the installed SDK header override:

```sh
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_SYSROOT=/Library/Developer/CommandLineTools/SDKs/MacOSX15.0.sdk
CPLUS_INCLUDE_PATH=/Library/Developer/CommandLineTools/SDKs/MacOSX15.0.sdk/usr/include/c++/v1 cmake --build build-release
python3 scripts/benchmark_control.py ./build-release/controlled_two_link
```

The script runs the controlled RK4 CLI with the tight-limit model and gains above for 20,000 steps at `dt=0.001 s`, writing CSV to `/dev/null`. It performs two warmups and times nine complete processes with `time.perf_counter_ns`; the reported statistic is the median wall time. One measured run returned **0.176795625 s median** (8.83978125 µs/step), with minimum **0.173744334 s** and maximum **0.528584583 s**. The large maximum illustrates local scheduling variability. This is end-to-end process and CSV-formatting time on this particular laptop and workload; it is not isolated integrator throughput, a GPU comparison, or a universal performance claim.

A later repeat of the same command after final checks returned **0.1741 s median** (8.705 µs/step), minimum **0.172315083 s**, maximum **0.176122333 s**. The two medians are close, while the earlier isolated slow run shows why a single wall time is insufficient.

## Final verification

The final Release build used the commands above. `ctest --test-dir build-release --output-on-failure` passed **13/13** cases, including the earlier single-link and two-link tests, Milestone 3 independent validation, Milestone 4 recovery/data checks, and Milestone 5 control checks. The following standalone commands also completed successfully:

```sh
python3 scripts/validate_two_link.py ./build-release/two_link
python3 scripts/generate_calibration_data.py --check
python3 scripts/fit_damping.py ./build-release/two_link
python3 scripts/damping_sensitivity.py ./build-release/two_link
python3 scripts/control_experiments.py ./build-release/controlled_two_link
python3 scripts/benchmark_control.py ./build-release/controlled_two_link
```

The Release calibration fit returned `b1=0.11999912271900111`, `b2=0.06000011016232093 kg·m²/s`, with held-out angle RMSE `1.2927968568597908e-7 rad` and speed RMSE `6.228141238314225e-7 rad/s`. Minor final-digit differences from the earlier [Milestone 4 report](calibration.md) reflect build-mode floating-point arithmetic; the physical conclusions are unchanged.
