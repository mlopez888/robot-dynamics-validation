# Milestone 1: single-link model

## Convention and assumptions

A massless, rigid rod of length `L` connects a fixed, frictionless pivot to a point mass `m`. Motion is planar. Angle `theta` is measured from the vertically downward rest position; positive angle is counterclockwise in the plane. Angular velocity `omega = d(theta)/dt` is positive in the same direction. Angles are continuous and are never wrapped. Gravity is uniform and downward. Optional viscous rotational damping applies torque `-b omega`; there is no actuator, contact, rod mass, or other friction.

SI inputs: `m` in kg, `L` in m, gravitational acceleration magnitude `g` in m/s², `b` in kg·m²/s (equivalently N·m·s/rad), `theta` in rad, `omega` in rad/s, and time step `dt` in s. Require `m,L,dt > 0`, `g,b >= 0`, and all inputs finite. Moment of inertia about the pivot is `I = m L²` in kg·m².

## Equation

`I theta_ddot + b theta_dot + m g L sin(theta) = 0`, hence

`theta_dot = omega`, `omega_dot = -(g/L) sin(theta) - (b/(m L²)) omega`.

Semi-implicit Euler computes `omega[n+1] = omega[n] + dt * omega_dot(theta[n],omega[n])` then `theta[n+1] = theta[n] + dt * omega[n+1]`. Classical RK4 applies its four stages to the coupled first-order state `(theta,omega)`. Both use fixed steps and IEEE double precision.

## Interface and output

CLI: `single_link euler|rk4 mass_kg length_m gravity_m_s2 damping_kg_m2_s theta0_rad omega0_rad_s dt_s steps`. `steps` is a nonnegative integer at most 10,000,000. Standard output is CSV with `time_s,theta_rad,omega_rad_s`, including initial state at time zero and `steps` updates. Numbers use 17 significant digits. Bad input writes an error to standard error and exits with code 2. State is not angle wrapped.

Library: `include/rdvl/single_link.hpp` exposes `rdvl::Parameters`, `rdvl::State`, `rdvl::Integrator`, `rdvl::acceleration`, and `rdvl::step`; invalid inputs throw `std::invalid_argument`. Milestone 2 added separate two-link types while preserving this single-link API. See the [two-link model](two-link-model.md) and its [independent Milestone 3 validation](milestone3-validation.md).

## Validation plan

The C++ test checks a hand-calculable semi-implicit first step, torque-free motion under both integrators, and rejected invalid parameters, states, steps, and method. The Python script launches the CLI and compares final state at 2 s with the independent small-angle solution `theta=A cos(sqrt(g/L)t)`, `omega=-A sqrt(g/L) sin(sqrt(g/L)t)` at `A=1e-4 rad`. It sweeps `dt=0.2,0.1,0.05,0.025 s` and prints absolute angle and angular-velocity errors with units. The analytical solution linearizes `sin(theta)`, so its error has a small nonzero floor; it is not an exact nonlinear oracle.
