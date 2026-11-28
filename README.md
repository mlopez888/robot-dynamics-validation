# Robot Dynamics Validation Lab

Milestones 1–4 implement a planar single-link pendulum, a coupled two-link rigid-body model with fixed-step semi-implicit Euler and RK4, independent two-link numerical validation, and damping calibration on synthetic training motions with held-out evaluation. See the [single-link model](docs/model.md), [two-link model](docs/two-link-model.md), [Milestone 3 validation results](docs/milestone3-validation.md), [calibration contract and results](docs/calibration.md), and [roadmap](docs/roadmap.md).

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
./build/single_link rk4 1 1 9.81 0 0.1 0 0.01 100 > trajectory.csv
python3 scripts/validate.py ./build/single_link
./build/two_link rk4 1 1 1 1 0.5 0.5 0.08333333333333333 0.08333333333333333 9.81 0.02 0.02 0.3 -0.2 0 0 0.01 100 > two_link_trajectory.csv
python3 scripts/validate_two_link.py ./build/two_link
python3 scripts/generate_calibration_data.py --check
python3 scripts/fit_damping.py ./build/two_link
python3 scripts/damping_sensitivity.py ./build/two_link
```

Requires a C++17 compiler, CMake 3.16+, and Python 3; no GPU or Python packages are required.

The two-link model uses an absolute shoulder angle and a relative elbow angle. Its CLI emits initial and updated states in CSV. `scripts/validate.py` checks the single-link small-angle solution; `scripts/validate_two_link.py` checks two-link trajectories against a separate Python mechanics implementation and reports time-step and energy studies. Milestone 4 fits `b1,b2` using frozen synthetic training motions and reports held-out errors. These scripts use only Python's standard library. Bounded control remains planned work.

On the Apple Command Line Tools installation used for the [reported run](docs/validation.md), the normal build could not find `<cmath>`. The validation document gives the SDK header override used there; apply it only if the normal build fails this way.
