# Milestone 2 verification

Milestone 2 adds coupled rigid-body dynamics, tests of individual terms and integration behavior, and a deterministic trajectory CLI. It does **not** include a separately implemented two-link reference, a convergence study, or an energy study; those are planned for Milestone 3.

On the Apple Silicon machine used for this run, AppleClang 16 could not find `<cmath>` through the default Command Line Tools search path. The local SDK header override was used for the build:

```sh
cmake -S . -B build-review -DCMAKE_OSX_SYSROOT=/Library/Developer/CommandLineTools/SDKs/MacOSX15.0.sdk
CPLUS_INCLUDE_PATH=/Library/Developer/CommandLineTools/SDKs/MacOSX15.0.sdk/usr/include/c++/v1 cmake --build build-review
ctest --test-dir build-review --output-on-failure
./build-review/two_link rk4 1 1 1 1 0.5 0.5 0.08333333333333333 0.08333333333333333 9.81 0.02 0.02 0.3 -0.2 0 0 0.01 100 > two_link_trajectory.csv
```

The C++ tests cover aligned and bent mass matrix entries, Coriolis/centrifugal, gravity and damping terms, equation residuals, static equilibrium, integration updates, invalid inputs, and the preserved single-link API. The Python CLI test checks the CSV schema, initial and final timestamps, deterministic output, and rejection of malformed input. CTest also runs the Milestone 1 analytical sweep. These are focused implementation checks, not independent validation of the two-link equations.

Result: **4/4 CTest cases passed**. The sample command wrote 102 lines: one header, the initial state, and 100 updates. The final row was:

```text
1,-0.12478151586094527,-0.26586322580472127,-0.61207977798561286,1.0248815085766136
```
