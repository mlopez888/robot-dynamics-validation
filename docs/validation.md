# Milestone 1 validation

This record documents the reported local validation run for the single-link pendulum on **Apple Silicon with AppleClang 16**. It covers the build, C++ tests, and an independent small-angle trajectory comparison. The model, conventions, and integration methods are specified in [model.md](model.md).

## Reproduce the reported run

Try the normal build commands in [README.md](../README.md) first. On the Apple Command Line Tools installation used for this run, the build failed at `<cmath>`. The following commands reproduced the reported measurements on that installation:

```sh
cmake -S . -B build -DCMAKE_OSX_SYSROOT=/Library/Developer/CommandLineTools/SDKs/MacOSX15.0.sdk
CPLUS_INCLUDE_PATH=/Library/Developer/CommandLineTools/SDKs/MacOSX15.0.sdk/usr/include/c++/v1 cmake --build build
ctest --test-dir build --output-on-failure
python3 scripts/validate.py ./build/single_link
```

The `CMAKE_OSX_SYSROOT` and `CPLUS_INCLUDE_PATH` values reflect the Command Line Tools installation used for this run. On that installation, the default C++ header search path did not resolve `cmath`; setting `CPLUS_INCLUDE_PATH` allowed the build to proceed. Other machines may use different SDK paths or need no override.

**Reported test result:** Both CTest cases passed. The Python script ran the independent analytical comparison summarized below.

## Analytical comparison

The reference is the linearized, undamped pendulum solution with these inputs:

| Quantity | Value |
| --- | ---: |
| Initial angle `theta(0)` | `0.0001 rad` |
| Initial angular velocity `omega(0)` | `0 rad/s` |
| Gravitational acceleration `g` | `9.81 m/s²` |
| Rod length `L` | `1 m` |
| Damping `b` | `0` |
| Comparison time | `2 s` |

At amplitude `A = 0.0001 rad`, the reference evaluates

```text
theta(t) = A cos(sqrt(g/L) · t)
omega(t) = -A sqrt(g/L) sin(sqrt(g/L) · t).
```

The validation script compares the simulated final angle and angular velocity against those values. Each entry below is an **absolute error at 2 s**, with the time step halved between successive rows for each method.

| Method | `dt` (s) | Angle error (rad) | Angular-velocity error (rad/s) |
| --- | ---: | ---: | ---: |
| Semi-implicit Euler | 0.2 | 3.276684956684e-6 | 3.500936083266e-5 |
| Semi-implicit Euler | 0.1 | 9.357283877110e-8 | 8.136079857386e-6 |
| Semi-implicit Euler | 0.05 | 1.089607334285e-7 | 1.998078370683e-6 |
| Semi-implicit Euler | 0.025 | 7.108632713018e-8 | 4.973099947557e-7 |
| RK4 | 0.2 | 4.138385574416e-7 | 2.141547565148e-6 |
| RK4 | 0.1 | 1.388121478075e-8 | 1.510519689748e-7 |
| RK4 | 0.05 | 4.676154235285e-10 | 9.723235243485e-9 |
| RK4 | 0.025 | 1.652074703711e-11 | 6.136351447063e-10 |

## What the results show

- RK4's angle and angular-velocity errors decrease at every refinement in this sweep. At the smallest tested step, they are approximately `1.65e-11 rad` and `6.14e-10 rad/s`, respectively.
- Semi-implicit Euler's angular-velocity error decreases at every refinement. Its angle error rises slightly from `dt = 0.1 s` to `0.05 s`; cancellation at this final time makes that single component nonmonotonic. The table should be read as final-state error for this experiment, not a general convergence-rate estimate.
- The reference replaces `sin(theta)` with `theta`. It is an independent check in the small-angle regime, but it is not an exact solution to the nonlinear equation. Refining the time step cannot remove that modeling difference.

These results support the reported single-link test and small-angle behavior for the specified inputs and time steps. The completed coupled model has separate [Milestone 2 documentation](two-link-model.md) and [Milestone 3 validation evidence](milestone3-validation.md); those studies do not change the scope of this historical single-link result.
