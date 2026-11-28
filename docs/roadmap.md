# Robot Dynamics Validation Lab roadmap

1. **Completed — single-link foundation:** document a point-mass pendulum, implement two integrators and deterministic CSV output, and check numerical behavior against a small-angle analytical reference.
2. **Completed — coupled two-link rigid-body dynamics:** define relative elbow and absolute shoulder coordinates, mass/inertia conventions, coupled terms, two integrators, a CSV CLI, and focused tests. See [two-link model](two-link-model.md) and [Milestone 2 verification](milestone2-verification.md).
3. **Completed — two-link independent validation:** compare against a separately constructed Python mechanics reference across coupled, gravity, and damped motions; measure time-step refinement and energy behavior. See [Milestone 3 measurements](milestone3-validation.md). The measured cases do not cover every parameter regime or long time horizon.
4. **Completed — synthetic damping calibration:** fit bounded viscous damping coefficients on frozen training motions, then evaluate predictions on separate held-out motions. See the [calibration contract and measured results](calibration.md). Hardware measurements and model mismatch remain untested.
5. **Completed — bounded PD control and reporting:** add independent shoulder/elbow torque limits, stage-aware integration, deterministic controlled CSV, tracking experiments, local Release CPU timing, and a technical-reviewer README. See the [control contract](control.md) and [measured results](control-results.md). These results cover one controlled workload and one laptop; they do not establish hardware behavior or universal performance.

All milestones target locally runnable C++17 on Apple Silicon without GPU dependencies.
