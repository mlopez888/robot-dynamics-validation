# Milestone 2: coupled two-link model

Two rigid planar links rotate about a fixed shoulder and an elbow. Link lengths are `l1,l2`; masses are `m1,m2`; centers of mass are at distances `r1,r2` from each link's proximal joint; and `I1,I2` are each link's moment of inertia **about its own center of mass**, perpendicular to the plane. The rod geometry is rigid and these parameters represent arbitrary rigid mass distributions. Uniform gravity points vertically downward. There are no actuators or contact forces.

`q1` is the **absolute** counterclockwise angle of link 1 from vertically downward, matching the single-link convention. `q2` is the **relative** counterclockwise angle from link 1 to link 2, so link 2's absolute angle is `q1+q2`. Both angles remain unwrapped. `w1=dq1/dt` and `w2=dq2/dt`. With horizontal `x` to the right and vertical `y` upward, the centers of mass are `(r1 sin q1,-r1 cos q1)` and `(l1 sin q1+r2 sin(q1+q2),-l1 cos q1-r2 cos(q1+q2))`.

![Two-link coordinate schematic with q1 measured counterclockwise from down and q2 relative to link 1](figures/two-link-coordinates.svg)

Units are SI: masses kg, lengths and COM offsets m, inertias kg·m², gravity magnitude m/s², angles rad, angular velocities rad/s, damping coefficients `b1,b2` kg·m²/s, and time step s. `m1,m2,l1,l2,dt` must be positive; `0<=r1<=l1`, `0<=r2<=l2`; `I1,I2,g,b1,b2` must be nonnegative. All values must be finite. To ensure a nonsingular mass matrix at every pose, `I1+m1*r1²>0` and `I2+m2*r2²>0`. Extremely scaled finite inputs can still make the floating-point matrix singular and are rejected at evaluation.

The unforced equation is `M(q) q_ddot + C(q,w) + G(q) + D(w) = 0`. Define `h=m2*l1*r2*sin(q2)` and `k=m2*l1*r2*cos(q2)`. The symmetric mass matrix is:

```text
M11 = I1+I2+m1*r1²+m2*(l1²+r2²)+2*k
M12 = I2+m2*r2²+k
M22 = I2+m2*r2²
```

The force vectors, in N·m, are:

```text
C1 = -h*(2*w1*w2+w2²)      C2 = h*w1²
G1 = (m1*r1+m2*l1)*g*sin(q1) + m2*r2*g*sin(q1+q2)
G2 = m2*r2*g*sin(q1+q2)
D1 = b1*w1                   D2 = b2*w2
```

Thus `q_ddot = M⁻¹[-C-G-D]`; `two_link_terms` exposes each term and `two_link_acceleration` solves the 2×2 system. Semi-implicit Euler updates both velocities with old-state acceleration, then updates both angles using the new velocities. Classical RK4 integrates the coupled four-component state `(q1,q2,w1,w2)` with four stages. Both use fixed time steps.

The separate API is in `include/rdvl/two_link.hpp`: `TwoLinkParameters`, `TwoLinkState`, `TwoLinkTerms`, `TwoLinkAcceleration`, `two_link_terms`, `two_link_acceleration`, and `two_link_step`. The existing single-link types and functions are unchanged. Invalid inputs, an unknown integrator, a nonpositive step, or a numerically singular/nonfinite solve raise `std::invalid_argument`.

CLI: `two_link euler|rk4 m1_kg m2_kg l1_m l2_m r1_m r2_m I1_kg_m2 I2_kg_m2 g_m_s2 b1_kg_m2_s b2_kg_m2_s q1_rad q2_rad w1_rad_s w2_rad_s dt_s steps`. `steps` is an integer from 0 to 10,000,000 inclusive. Standard output is deterministic CSV with `time_s,q1_rad,q2_rad,w1_rad_s,w2_rad_s`, including the initial state at `t=0` and then one row per step. Values use 17 significant digits. Invalid input writes an error to standard error and exits with code 2. The CLI does not wrap angles. For a one-second, 100-step trajectory:

```sh
./build/two_link rk4 1 1 1 1 0.5 0.5 0.08333333333333333 0.08333333333333333 9.81 0.02 0.02 0.3 -0.2 0 0 0.01 100 > two_link_trajectory.csv
```
