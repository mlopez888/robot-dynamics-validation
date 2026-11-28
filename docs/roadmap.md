# Robot Dynamics Validation Lab roadmap

1. **Single-link foundation (this milestone):** document a point-mass pendulum, implement two integrators and deterministic CSV output, and check numerical behavior independently.
2. **Coupled two-link rigid-body dynamics:** define joint coordinates and mass/inertia conventions, implement coupled mass matrix, Coriolis/centrifugal, gravity, and damping terms.
3. **Independent validation:** compare against a separately implemented reference and run time-step convergence and energy studies.
4. **Damping calibration:** fit parameters using training motions, then evaluate predictions on held-out motions.
5. **Bounded PD control and reporting:** add actuator limits, profile local CPU performance, publish reproducible results and a recruiter-focused README.

All milestones target locally runnable C++17 on Apple Silicon without GPU dependencies.
