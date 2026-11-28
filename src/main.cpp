#include "rdvl/single_link.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
  try {
    if (argc != 10) throw std::invalid_argument("usage: single_link euler|rk4 mass_kg length_m gravity_m_s2 damping_kg_m2_s theta0_rad omega0_rad_s dt_s steps");
    const std::string name = argv[1];
    rdvl::Integrator method;
    if (name == "euler") method = rdvl::Integrator::SemiImplicitEuler;
    else if (name == "rk4") method = rdvl::Integrator::RK4;
    else throw std::invalid_argument("method must be euler or rk4");
    auto number = [](const char* value) {
      std::size_t used = 0;
      double result = std::stod(value, &used);
      if (used != std::string(value).size() || !std::isfinite(result)) throw std::invalid_argument("invalid number");
      return result;
    };
    rdvl::Parameters p{number(argv[2]), number(argv[3]), number(argv[4]), number(argv[5])};
    rdvl::State s{number(argv[6]), number(argv[7])};
    double dt = number(argv[8]);
    std::size_t used = 0;
    const std::string steps_text = argv[9];
    if (steps_text.empty() || steps_text[0] == '-') throw std::invalid_argument("steps must be nonnegative integer");
    unsigned long long steps = std::stoull(steps_text, &used);
    if (used != steps_text.size() || steps > 10000000) throw std::invalid_argument("steps out of range");
    // Validate even for a zero-step trajectory before writing the header.
    rdvl::acceleration(p, s);
    if (dt <= 0) throw std::invalid_argument("dt must be positive");
    if (!std::isfinite(dt * static_cast<double>(steps))) throw std::invalid_argument("time range overflow");
    std::cout << std::setprecision(17) << "time_s,theta_rad,omega_rad_s\n";
    for (unsigned long long i = 0; i <= steps; ++i) {
      std::cout << static_cast<double>(i) * dt << ',' << s.theta_rad << ',' << s.omega_rad_s << '\n';
      if (i < steps) s = rdvl::step(p, s, dt, method);
    }
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 2;
  }
}
