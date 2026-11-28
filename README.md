# Robot Dynamics Validation Lab

Milestone 1 implements a planar single-link pendulum with fixed-step semi-implicit Euler and RK4. See [model](docs/model.md), [validation](docs/validation.md), and [roadmap](docs/roadmap.md).

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
./build/single_link rk4 1 1 9.81 0 0.1 0 0.01 100 > trajectory.csv
python3 scripts/validate.py ./build/single_link
```

Requires a C++17 compiler, CMake 3.16+, and Python 3; no GPU or Python packages are required.
