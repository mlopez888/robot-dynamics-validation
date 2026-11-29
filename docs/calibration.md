# Milestone 4 calibration contract

Only the viscous coefficients `b1` at the shoulder coordinate and `b2` at the relative elbow coordinate are fitted. Each has units kg·m²/s and a closed bound `0 <= b <= 0.5`. All other physical parameters and each motion's initial state are fixed to `data/calibration/manifest.json`. Angles are unwrapped, with the conventions in [two-link model](two-link-model.md). The observations are synthetic outputs of the independent Python mechanics reference, **not measured robot data**.

The split is fixed before fitting: `shoulder_release` and `opposed_velocity` are training motions; `elbow_release` and `mixed_motion` are held out. The held-out CSV files may be used only after the optimizer has returned its parameters. No held-out error, state, or gradient enters the training objective or parameter selection.

Each motion has a separate UTF-8 CSV with exactly `time_s,q1_rad,q2_rad,w1_rad_s,w2_rad_s`, including the initial row. Time is in seconds, angles in radians, speeds in radians/second. Samples are every `0.05 s` from `0` through `1.5 s` inclusive. Reference generation uses RK4 at `0.001 s`; C++ predictions use RK4 at `0.005 s` and are sampled at the observation times. Initial conditions and non-damping physical parameters come from the manifest, not from the CSV.

The fit minimizes mean squared scaled state residual over **training** motions and noninitial samples: angle residuals are in rad; velocity residuals are multiplied by `0.1 s` to give rad-equivalent scale. Equal weight is given to all four components and all samples. The reported angle RMSE is in rad and speed RMSE is in rad/s, without this weighting. Bounded deterministic coordinate minimization uses 32-step golden-section line searches for each coefficient, starting from `(0.25,0.25)` and alternating coordinates for six sweeps. A bounded finite-difference Newton refinement (step `0.0001 kg·m²/s`, at most 12 iterations with backtracking) follows. Every candidate is scored on training only. No random seed is needed.

## Reproduce

From the repository root, after building the C++ CLI:

```sh
python3 scripts/generate_calibration_data.py --check
python3 scripts/fit_damping.py ./build-review/two_link
python3 scripts/damping_sensitivity.py ./build-review/two_link
ctest --test-dir build-review --output-on-failure
```

To regenerate the committed synthetic files, omit `--check`. The generator writes four CSV files using the manifest and Python reference. `--check` requires the expected files, headers, row counts, column order, finite numeric values, and exactly matching numeric time grid and initial states. It compares subsequent state values to the frozen CSVs with an absolute tolerance of `1e-10 rad` for angles and `1e-10 rad/s` for speeds, with no relative tolerance. The original Mac generation matched the committed files byte for byte; an Ubuntu run differed by at most `1.4568346529131304e-12 rad` in angles and `1.1996070803377279e-11 rad/s` in speeds while matching times exactly. The tolerance exceeds those observed platform differences and rejects state changes of `1e-7` in a focused test. The fit script prints JSON to standard output; the sensitivity script prints comma-separated records. Both exit nonzero if a required check fails. CTest runs recovery, bounds, malformed-data, split-isolation, data-reproduction, and sensitivity checks. The C++ APIs and model are unchanged.

## Measured synthetic results

On the frozen training split, the fitted coefficients were `b1=0.1199991227190017 kg·m²/s` and `b2=0.06000011016232086 kg·m²/s`, versus synthetic truth `0.12` and `0.06`. The respective absolute parameter errors were about `8.77e-7` and `1.10e-7 kg·m²/s`.

| Metric | Training | Held out |
| --- | ---: | ---: |
| Angle RMSE (rad) | 1.2396329797581952e-7 | 1.2927968564175398e-7 |
| Angular-velocity RMSE (rad/s) | 5.234910632074608e-7 | 6.228141235371774e-7 |

The training objective was `9.053664088811298e-15 rad²`. Held-out errors were computed **after** parameter selection. They are predictive checks on different synthetic initial motions from the same fixed physical model and damping truth; they are not evidence of accuracy on measured hardware or misspecified physics.

## Sensitivity and identifiability

At the true pair, the training objective was `9.668635455318e-17 rad²`. Holding one parameter fixed and moving the other by `±0.02 kg·m²/s` gave:

| Perturbation | Training objective (rad²) |
| --- | ---: |
| `b1=0.10` | 4.395721673195e-6 |
| `b1=0.14` | 4.278695593286e-6 |
| `b2=0.04` | 7.694766707014e-4 |
| `b2=0.08` | 4.985246630912e-4 |

For these motions, the objective changes less under the same `b1` perturbation than under a `b2` perturbation, so `b1` is locally less sensitive. At the downward rest equilibrium, all velocities and damping torques are zero. The objective was exactly zero for `(b1,b2)=(0,0)`, `(0.12,0.06)`, and `(0.5,0.5)`: damping is unidentifiable from that motion. This is a structural limitation, not an optimizer failure.
