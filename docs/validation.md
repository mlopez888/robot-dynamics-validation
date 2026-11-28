# Milestone 1 validation (Apple Silicon, AppleClang 16)

Commands run:

```sh
cmake -S . -B build -DCMAKE_OSX_SYSROOT=/Library/Developer/CommandLineTools/SDKs/MacOSX15.0.sdk
CPLUS_INCLUDE_PATH=/Library/Developer/CommandLineTools/SDKs/MacOSX15.0.sdk/usr/include/c++/v1 cmake --build build
ctest --test-dir build --output-on-failure
python3 scripts/validate.py ./build/single_link
```

The local Command Line Tools installation requires `CPLUS_INCLUDE_PATH` because its default C++ header path lacks `cmath`. Both CTest cases passed. The independent analytical reference uses `theta(0)=0.0001 rad`, `omega(0)=0 rad/s`, `g=9.81 m/s²`, `L=1 m`, no damping, and final time 2 s.

| Method | dt (s) | Absolute angle error (rad) | Absolute angular velocity error (rad/s) |
|---|---:|---:|---:|
| semi-implicit Euler | 0.2 | 3.276684956684e-6 | 3.500936083266e-5 |
| semi-implicit Euler | 0.1 | 9.357283877110e-8 | 8.136079857386e-6 |
| semi-implicit Euler | 0.05 | 1.089607334285e-7 | 1.998078370683e-6 |
| semi-implicit Euler | 0.025 | 7.108632713018e-8 | 4.973099947557e-7 |
| RK4 | 0.2 | 4.138385574416e-7 | 2.141547565148e-6 |
| RK4 | 0.1 | 1.388121478075e-8 | 1.510519689748e-7 |
| RK4 | 0.05 | 4.676154235285e-10 | 9.723235243485e-9 |
| RK4 | 0.025 | 1.652074703711e-11 | 6.136351447063e-10 |

The Euler angle error is nonmonotonic at two intermediate steps due to cancellation at this particular final time; angular-velocity error decreases at each refinement. The reference is linearized and therefore has a finite small-angle modeling error. The completed coupled model has separate [Milestone 2 documentation](two-link-model.md) and [Milestone 3 validation evidence](milestone3-validation.md); those studies do not change the scope of this historical single-link result.
