#include "rdvl/single_link.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

void check(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
void near(double a, double b, double tol, const char* message) { check(std::abs(a-b) < tol, message); }
template<class F> void invalid(F f) {
  try { f(); } catch (const std::invalid_argument&) { return; }
  throw std::runtime_error("expected invalid_argument");
}
int main() {
  try {
    const rdvl::Parameters p{2, 1, 10, 0};
    const rdvl::State s{std::asin(0.5), 1};
    // Acceleration = -5 rad/s^2; with h=.1, omega1=.5, theta1=theta0+.05.
    auto first = rdvl::step(p, s, 0.1, rdvl::Integrator::SemiImplicitEuler);
    near(first.omega_rad_s, 0.5, 1e-14, "hand-calculated omega");
    near(first.theta_rad, s.theta_rad+0.05, 1e-14, "hand-calculated theta");
    const rdvl::Parameters free{2, 1, 0, 0};
    for (auto method : {rdvl::Integrator::SemiImplicitEuler, rdvl::Integrator::RK4}) {
      auto out = rdvl::step(free, s, 0.25, method);
      near(out.omega_rad_s, 1, 1e-14, "zero gravity and damping omega");
      near(out.theta_rad, s.theta_rad+0.25, 1e-14, "zero gravity and damping theta");
      invalid([&]{ rdvl::step(p, s, 0, method); });
      invalid([&]{ rdvl::step(p, s, std::numeric_limits<double>::quiet_NaN(), method); });
      invalid([&]{ rdvl::step({0,1,10,0}, s, .1, method); });
      invalid([&]{ rdvl::step({2,0,10,0}, s, .1, method); });
      invalid([&]{ rdvl::step({2,1,-1,0}, s, .1, method); });
      invalid([&]{ rdvl::step({2,1,10,-1}, s, .1, method); });
      invalid([&]{ rdvl::step(p, {NAN,0}, .1, method); });
    }
    invalid([&]{ rdvl::step(p, s, .1, static_cast<rdvl::Integrator>(99)); });
    std::cout << "single_link_tests passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
