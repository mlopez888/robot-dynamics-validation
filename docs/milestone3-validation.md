# Milestone 3: independent two-link validation

## Reference and scope

The Python 3 standard-library reference in [`scripts/two_link_reference.py`](../scripts/two_link_reference.py) starts with the COM positions in the [two-link model](two-link-model.md). It differentiates those positions to form translational velocity Jacobians. It assembles kinetic energy from the two COM velocities and the links' absolute angular velocities, `w1` and `w1+w2`. It differentiates the resulting mass matrix numerically (central difference, `1e-5 rad`) to obtain Christoffel velocity terms, and obtains gravity from the COM height derivatives. It then solves the two-coordinate Lagrange system and integrates it with its own RK4. The Python reference does not load, call, or translate the C++ expanded force formulas. Both implementations use the same documented physical convention, so this is an independent implementation check rather than experimental ground truth.

Run from the repository root after building:

```sh
python3 scripts/validate_two_link.py ./build-review/two_link
python3 scripts/validate_two_link.py ./build-review/two_link --study comparison
python3 scripts/validate_two_link.py ./build-review/two_link --study convergence
python3 scripts/validate_two_link.py ./build-review/two_link --study energy
ctest --test-dir build-review --output-on-failure
```

`--study all` is the default. The script prints comma-separated records to standard output and exits nonzero if a check fails. CTest runs both the reference unit checks and the complete script. There are no third-party Python packages.

## Trajectory comparisons

Three cases use `T=1 s`, CLI step `0.005 s`, and Python reference step `0.0005 s`. Errors are maxima over all 201 aligned samples and both joint components; angle and angular-velocity errors are reported separately. The reference is also recomputed at `0.00025 s`; the difference at the final state was at most `2.43e-12 rad` and `1.73e-11 rad/s` across these cases.

| Case | Parameters `(m1,m2,l1,l2,r1,r2,I1,I2,g,b1,b2)` | Initial `(q1,q2,w1,w2)` |
| --- | --- | --- |
| Coupled | `(1,1,1,1,.5,.5,1/12,1/12,9.81,0,0)` | `(.3,-.7,.4,-.2)` |
| Gravity | `(1.4,.7,.8,.6,.35,.25,.09,.03,9.81,0,0)` | `(.8,.4,0,0)` |
| Damped | `(.9,1.3,1.1,.9,.45,.4,.08,.11,9.81,.18,.09)` | `(-.5,.9,.7,-.4)` |

Masses are kg, lengths m, inertias kg·m², gravity m/s², damping kg·m²/s, angles rad, and speeds rad/s.

| Case | Method | Max angle error (rad) | Max speed error (rad/s) |
| --- | --- | ---: | ---: |
| Coupled | Euler | 1.895390546e-2 | 8.579013091e-2 |
| Coupled | RK4 | 3.774905460e-8 | 1.476624931e-7 |
| Gravity | Euler | 6.322307011e-3 | 2.854739659e-2 |
| Gravity | RK4 | 3.718244351e-8 | 2.062177526e-7 |
| Damped | Euler | 2.093099954e-2 | 7.436390756e-2 |
| Damped | RK4 | 3.863349629e-8 | 2.046355476e-7 |

The automated pass limits for these cases are `0.06 rad` and `0.2 rad/s` for Euler, `2e-6 rad` and `2e-5 rad/s` for RK4, plus `1e-8` in each corresponding unit for reference-step refinement. These limits are deliberately above the measured errors and apply only to the listed cases.

## Time-step refinement

![Log-scale final angle errors for Euler and RK4 versus time step in the specified one-second coupled motion](figures/two-link-convergence.svg)

Regenerate this chart from the same C++ runs and independent Python reference used below with `python3 scripts/render_validation_figures.py` after building the CLIs.

For the coupled case, the script compares C++ final state at `T=1 s` with the Python RK4 final state at `dt=0.00025 s`. The table reports the maximum absolute error across the two angle components and across the two angular-velocity components separately. It does not compare Euler and RK4 to their own same-step implementation.

| Method | `dt` (s) | Final angle error (rad) | Final speed error (rad/s) |
| --- | ---: | ---: | ---: |
| Euler | .04 | 6.656995690e-2 | 5.230818695e-1 |
| Euler | .02 | 3.311542121e-2 | 2.622858180e-1 |
| Euler | .01 | 1.670901653e-2 | 1.321616501e-1 |
| Euler | .005 | 8.418762814e-3 | 6.645409596e-2 |
| RK4 | .04 | 1.221883596e-4 | 8.651392385e-5 |
| RK4 | .02 | 5.168511930e-6 | 2.392670735e-5 |
| RK4 | .01 | 2.360922231e-7 | 2.074373083e-6 |
| RK4 | .005 | 1.193274723e-8 | 1.472986106e-7 |

Euler's errors approximately halve with each halved step. RK4's angle error decreases by about 20–24× per halving here, while its speed error ratios vary from about 3.6× to 14×. The automated check requires the finest step to improve both components by at least 4× (Euler) or 100× (RK4) versus the coarsest. These are empirical results for one one-second motion, not a fitted global order or a guarantee for other states and time horizons.

## Energy and damping

Mechanical energy is `E = 0.5*wᵀM(q)w + g*(m1*y1+m2*y2)` in joules. The continuous unforced model predicts `dE/dt = -b1*w1²-b2*w2²`: constant energy without damping and nonincreasing energy with nonnegative damping. The study uses initial state `(.5,-.7,.6,-.3)`, default unit-link parameters, `T=2 s`, and `dt=.005 s`. The damped run uses `(b1,b2)=(.2,.1) kg·m²/s`. Damping work is approximated by trapezoidal integration of `b1*w1²+b2*w2²`; the work residual is `E(T)-E(0)+integrated dissipation`.

| Method | Damping | `E(T)-E(0)` (J) | Max `|E(t)-E(0)|` (J) | Work residual (J) |
| --- | --- | ---: | ---: | ---: |
| Euler | zero | -6.220202842e-2 | 9.907696449e-2 | -6.220202842e-2 |
| Euler | positive | -1.281872601 | 1.281872601 | -1.992696227e-2 |
| RK4 | zero | -4.411329257e-8 | 7.975310012e-8 | -4.411329257e-8 |
| RK4 | positive | -1.281641611 | 1.281641611 | 1.025888139e-5 |

The undamped Euler drift is numerical error, not physical damping. The damped energy decrease combines physical dissipation and integration error; the work residual estimates their mismatch at this step size. Checks require undamped maximum drift below `0.2 J` for Euler and `1e-5 J` for RK4, damped final loss greater than `0.01 J`, and absolute work residual below `0.2 J` for Euler and `1e-4 J` for RK4. These tolerances are tied to these measured runs; they do not imply long-term energy conservation or monotonic discrete energy for every step.
