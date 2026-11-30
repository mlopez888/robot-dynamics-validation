# Robot Dynamics Validation Lab

[![Linux CI](https://github.com/mlopez888/robot-dynamics-validation/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/mlopez888/robot-dynamics-validation/actions/workflows/ci.yml)

A locally runnable C++17 simulation and validation project for planar robot dynamics. It progresses from a point-mass pendulum to a coupled rigid-body two-link arm, checks the dynamics against a separately constructed Python mechanics reference, fits viscous damping on synthetic training motions, and evaluates bounded PD tracking. It runs on an Apple Silicon laptop without a GPU or third-party Python packages.

I built this project to practice a part of robotics software that is easy to overlook: checking whether a simulation is actually behaving as its equations predict. I started with a pendulum I could validate analytically, then added coupled dynamics, parameter fitting, and bounded control. One useful surprise was that synthetic calibration CSVs differed in their last few digits between macOS and Linux; diagnosing that CI failure helped me define a check that preserves the important data guarantees without requiring identical floating point output.

## What is implemented

| Milestone | Deliverable | Evidence |
| --- | --- | --- |
| 1 | Single-link semi-implicit Euler and RK4 | [Model](docs/model.md), [small-angle validation](docs/validation.md) |
| 2 | Coupled two-link mass, velocity, gravity, and damping terms | [Model and CLI](docs/two-link-model.md), [focused verification](docs/milestone2-verification.md) |
| 3 | Independent two-link trajectory, step-size, and energy studies | [Measured validation](docs/milestone3-validation.md) |
| 4 | Bounded damping fit on frozen synthetic training motions; held-out prediction check | [Calibration contract and results](docs/calibration.md) |
| 5 | Bounded PD control, applied-torque CSV, tracking experiments, local CPU timing | [Control contract](docs/control.md), [results](docs/control-results.md) |

## A look at the motion

![Synthetic two-link shoulder-release trajectory showing the absolute shoulder angle q1 and relative elbow angle q2 over 1.5 seconds](docs/figures/shoulder-release.svg)

A 1.5-second **synthetic** shoulder-release motion from the frozen training data. `q1` is the absolute shoulder angle and `q2` is the relative elbow angle; both are continuous and unwrapped. Rebuild this figure from the committed CSV with `python3 scripts/render_shoulder_release.py`.

![Simulated controlled tracking at generous and tight joint torque limits, showing target and actual shoulder and elbow angles over two seconds](docs/figures/controlled-tracking.svg)

The **simulated** bounded PD runs compare target (dashed) and actual (solid) joint angles. The panels show each joint's torque limit and the overall angle RMSE. Rebuild the figure with `python3 scripts/render_validation_figures.py` after building the CLIs; the [control results](docs/control-results.md) give the exact experiment and metric definition.

The [roadmap](docs/roadmap.md) records the scope and remaining limitations. The shoulder angle is absolute from downward; the elbow angle is relative to link 1. Both are continuous and unwrapped. The project uses fixed-step integration and SI units throughout.

## Why trust the results?

- The single-link solver is checked against a [small-angle analytical solution](docs/validation.md), including a time-step sweep.
- The two-link solver is compared with a [separately implemented mechanics reference](docs/milestone3-validation.md), then checked for numerical refinement and energy behavior.
- Damping is fitted only on frozen **synthetic training motions**; [separate held-out motions](docs/calibration.md) measure prediction error after fitting.
- [Bounded control experiments](docs/control-results.md) report both tracking error and applied torque, so saturation is visible.
- [Fixed-seed robustness tests](docs/robustness.md) exercise valid model ranges, boundary cases, and longer energy trajectories. The [Linux CI workflow](.github/workflows/ci.yml) runs the full test suite on pushes and pull requests. CPU wall-clock timing is reported separately and is not a CI pass/fail threshold.

These checks cover finite parameter ranges and time horizons. There is no hardware validation, and the reported CPU measurements are specific to an Apple M2 laptop and the measured workload.

## Build and run

Requires CMake 3.16+, a C++17 compiler, and Python 3. From the repository root:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
python3 scripts/validate_two_link.py ./build/two_link
python3 scripts/generate_calibration_data.py --check
python3 scripts/fit_damping.py ./build/two_link
python3 scripts/control_experiments.py ./build/controlled_two_link
python3 scripts/benchmark_control.py ./build/controlled_two_link
```

On the Apple Command Line Tools installation used for the reported run, the default header path did not resolve `<cmath>`. The [results report](docs/control-results.md) gives the installed SDK override used for its Release build. Other machines may need no override or a different SDK path.

The CLI programs are `single_link`, `two_link`, and `controlled_two_link`. Each writes deterministic CSV to standard output and includes the initial state. Their full argument order, units, and columns are in the linked model and control documents. For a complete controlled example, see the [control contract](docs/control.md).

## Evidence and limits

Milestone 3 compares C++ trajectories against a Python implementation assembled from center-of-mass geometry and a differentiated kinetic metric. Milestone 4 observations are **synthetic**, generated by that reference; the held-out motions differ in initial conditions but share the same fixed model. Milestone 5 reports tracking error and actual saturated torque for one controlled workload. The CPU timing is an end-to-end Release CLI measurement on one Apple M2 laptop, including CSV formatting; it is not a general throughput guarantee. Hardware data, contact, and GPU execution are outside this project.
