# Seeded robustness and longer-horizon checks

`seeded_dynamics_tests` uses `std::mt19937_64` with fixed seed `0x5EED2026` (decimal `1592598566`) for 128 valid cases. It samples masses in `[0.5,2] kg`, link lengths in `[0.5,1.5] m`, COM fractions in `[0.2,0.8]`, COM inertias in `[0.02,0.2] kg·m²`, gravity magnitude in `[0,12] m/s²`, damping in `[0,0.3] kg·m²/s`, angles in `[-3,3] rad`, and speeds in `[-2,2] rad/s`. Fixed boundary cases additionally set both damping coefficients to zero every 11th case, gravity to zero every 23rd, first-link COM to its joint and second-link COM to its distal end every 29th, and shoulder torque limit to zero every 17th. The seed, case index, physical parameters, state, gains, limits, and reference are printed on failure.

The test constructs an independent mass matrix from COM velocity Jacobians, checks its symmetry and agreement with `two_link_terms`, tests positive definiteness through the leading minor and determinant, requires finite accelerations, and checks applied PD torque against each limit. It samples a specified finite parameter domain; it does not prove the model valid for all finite inputs or all long trajectories. C++ standard-library distributions may produce different sample values on different implementations even with the same engine seed, but reruns on one implementation are reproducible and failing parameters are printed.

`long_horizon_energy_test` uses initial state `(0.35,-0.5,0.2,-0.1)`, default unit-link parameters, steps of `0.005 s`, and durations of `10` and `20 s`. It evaluates mechanical energy from the separately constructed Python mass matrix. For damping, it compares total energy change with trapezoidal dissipation work. The 20-second measurements on the local Release build were:

| Method | Damping `(b1,b2)` (kg·m²/s) | Max undamped drift (J) | Energy change (J) | Work residual (J) |
| --- | --- | ---: | ---: | ---: |
| Euler | `(0,0)` | 0.167128295 | -0.156297246 | -0.156297246 |
| RK4 | `(0,0)` | 8.911174021e-8 | -8.080928282e-8 | -8.080928282e-8 |
| Euler | `(0.2,0.1)` | — | -0.879341544 | -0.005430718258 |
| RK4 | `(0.2,0.1)` | — | -0.879650839 | 2.217175376e-6 |

The checks allow undamped maximum drift below `0.3 J` for Euler and `1e-5 J` for RK4. For damped motion, final energy must fall by more than `0.5 J`; absolute work-balance residual must remain below `0.02 J` for Euler and `1e-4 J` for RK4. These thresholds exceed the measured values at the specified step and time horizon. They do not require exact Euler energy conservation or a decrease at every discrete damped step.

Reproduce after a Release build:

```sh
ctest --test-dir build -R 'seeded_dynamics_tests|long_horizon_energy_test' --output-on-failure
./build/seeded_dynamics_tests
python3 tests/long_horizon_energy_test.py ./build/two_link
```

The [Linux workflow](../.github/workflows/ci.yml) runs the full CTest suite on `ubuntu-24.04` pushes and pull requests. It does not run the [CPU benchmark](../scripts/benchmark_control.py) as a pass/fail gate; wall-clock timing depends on runner load and hardware.
