# Milestone 5: bounded PD control contract

The controller acts on the model's `q1` **absolute shoulder** coordinate and `q2` **relative elbow** coordinate. Angles and errors are continuous and unwrapped. Each target is `q_ref_i(t)=offset_i+amplitude_i*sin(frequency*t)` and its velocity is `w_ref_i(t)=amplitude_i*frequency*cos(frequency*t)`. The same nonnegative frequency applies to both joints. Zero amplitude gives a constant target.

At each controller evaluation, `raw_tau_i = kp_i*(q_ref_i-q_i) + kd_i*(w_ref_i-w_i)` and `tau_i = clamp(raw_tau_i,-limit_i,+limit_i)`. Saturation occurs **before** torque enters `M(q) q_ddot + C(q,w)+G(q)+D(w)=tau`. No gravity compensation or integral action is present. The shoulder and elbow torque limits apply independently. `kp` has units N·m/rad, `kd` N·m·s/rad, limits and applied torques N·m; reference offsets/amplitudes are rad, frequency rad/s, and time s. Gains and limits are nonnegative and finite; a zero limit disables that actuator. All reference parameters, state components, time, and step must be finite, and `time>=0`, `dt>0`. The physical model retains its Milestone 2 parameter bounds.

Semi-implicit Euler evaluates reference and saturated control **once at the start** of a step, updates both velocities using that acceleration, then both positions with the new velocities. Classical RK4 reevaluates reference, PD error, and saturation at each of its four stage states and stage times `(t,t+h/2,t+h/2,t+h)`. This makes the controlled vector field time dependent. The CSV applied-torque columns are recomputed from each output row's state and time; for RK4 they are the instantaneous control at that row, not an average of the four internal stage torques.

The separate public API is in `include/rdvl/control.hpp`. Existing single-link and two-link types/functions are unchanged. Invalid or nonfinite input, numerical singularity, or a nonfinite result raises `std::invalid_argument`.

CLI argument order is `controlled_two_link euler|rk4 m1 m2 l1 l2 r1 r2 I1 I2 g b1 b2 q1 q2 w1 w2 kp1 kp2 kd1 kd2 limit1 limit2 offset1 offset2 amplitude1 amplitude2 frequency dt steps`. Physical and state units match the [two-link model](two-link-model.md); gains, limits, and reference units are above. `steps` is an integer from 0 through 10,000,000. Invalid input writes a diagnostic to standard error and exits 2. The CSV includes the initial row and has columns `time_s,q1_ref_rad,q2_ref_rad,w1_ref_rad_s,w2_ref_rad_s,q1_rad,q2_rad,w1_rad_s,w2_rad_s,e1_rad,e2_rad,tau1_nm,tau2_nm`. `e_i=q_ref_i-q_i`; torque columns are the **applied, saturated** torque in N·m. Values use 17 significant digits.

For a two-second tight-limit run from the repository root:

```sh
./build/controlled_two_link rk4 1 1 1 1 0.5 0.5 0.08333333333333333 0.08333333333333333 9.81 0.02 0.02 0 0 0 0 20 20 5 5 0.5 0.3 0.2 -0.1 0.1 0.08 2 0.005 400 > controlled_trajectory.csv
```
