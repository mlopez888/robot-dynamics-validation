#include "rdvl/single_link.hpp"
#include <cmath>
#include <stdexcept>

namespace rdvl {
namespace {
void validate(const Parameters& p, const State& s) {
  if (!std::isfinite(p.mass_kg) || p.mass_kg <= 0 ||
      !std::isfinite(p.length_m) || p.length_m <= 0 ||
      !std::isfinite(p.gravity_m_s2) || p.gravity_m_s2 < 0 ||
      !std::isfinite(p.damping_kg_m2_s) || p.damping_kg_m2_s < 0 ||
      !std::isfinite(s.theta_rad) || !std::isfinite(s.omega_rad_s))
    throw std::invalid_argument("invalid single-link parameters or state");
}
struct Derivative { double theta; double omega; };
Derivative derivative(const Parameters& p, const State& s) {
  return {s.omega_rad_s, -p.gravity_m_s2 / p.length_m * std::sin(s.theta_rad)
      - p.damping_kg_m2_s / (p.mass_kg * p.length_m * p.length_m) * s.omega_rad_s};
}
State offset(const State& s, const Derivative& k, double h) {
  return {s.theta_rad + h * k.theta, s.omega_rad_s + h * k.omega};
}
}
double acceleration(const Parameters& p, const State& s) {
  validate(p, s);
  return derivative(p, s).omega;
}
State step(const Parameters& p, const State& s, double dt_s, Integrator method) {
  validate(p, s);
  if (!std::isfinite(dt_s) || dt_s <= 0) throw std::invalid_argument("dt must be positive and finite");
  State out{};
  if (method == Integrator::SemiImplicitEuler) {
    out.omega_rad_s = s.omega_rad_s + dt_s * derivative(p, s).omega;
    out.theta_rad = s.theta_rad + dt_s * out.omega_rad_s;
  } else if (method == Integrator::RK4) {
    const auto k1 = derivative(p, s);
    const auto k2 = derivative(p, offset(s, k1, dt_s / 2));
    const auto k3 = derivative(p, offset(s, k2, dt_s / 2));
    const auto k4 = derivative(p, offset(s, k3, dt_s));
    out = {s.theta_rad + dt_s / 6 * (k1.theta + 2*k2.theta + 2*k3.theta + k4.theta),
           s.omega_rad_s + dt_s / 6 * (k1.omega + 2*k2.omega + 2*k3.omega + k4.omega)};
  } else throw std::invalid_argument("unknown integrator");
  if (!std::isfinite(out.theta_rad) || !std::isfinite(out.omega_rad_s))
    throw std::invalid_argument("nonfinite integration result");
  return out;
}
}
