#pragma once

namespace rdvl {
struct Parameters { double mass_kg; double length_m; double gravity_m_s2; double damping_kg_m2_s; };
struct State { double theta_rad; double omega_rad_s; };
enum class Integrator { SemiImplicitEuler, RK4 };

// Throws std::invalid_argument for invalid parameters or state.
double acceleration(const Parameters& p, const State& s);
// Also rejects an invalid time step or integrator.
State step(const Parameters& p, const State& s, double dt_s, Integrator method);
}
