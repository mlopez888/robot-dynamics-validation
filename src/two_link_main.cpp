#include "rdvl/two_link.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
  try {
    if (argc != 19) throw std::invalid_argument("usage: two_link euler|rk4 m1_kg m2_kg l1_m l2_m r1_m r2_m I1_kg_m2 I2_kg_m2 g_m_s2 b1_kg_m2_s b2_kg_m2_s q1_rad q2_rad w1_rad_s w2_rad_s dt_s steps");
    const std::string name=argv[1];
    rdvl::Integrator method;
    if (name=="euler") method=rdvl::Integrator::SemiImplicitEuler;
    else if (name=="rk4") method=rdvl::Integrator::RK4;
    else throw std::invalid_argument("method must be euler or rk4");
    auto number=[](const char* value) {
      std::size_t used=0;
      const std::string text=value;
      double x=std::stod(text,&used);
      if (used!=text.size() || !std::isfinite(x)) throw std::invalid_argument("invalid number");
      return x;
    };
    rdvl::TwoLinkParameters p{number(argv[2]),number(argv[3]),number(argv[4]),number(argv[5]),
      number(argv[6]),number(argv[7]),number(argv[8]),number(argv[9]),number(argv[10]),
      number(argv[11]),number(argv[12])};
    rdvl::TwoLinkState s{number(argv[13]),number(argv[14]),number(argv[15]),number(argv[16])};
    const double dt=number(argv[17]);
    const std::string steps_text=argv[18];
    if (steps_text.empty() || steps_text[0]=='-') throw std::invalid_argument("steps must be nonnegative integer");
    std::size_t used=0;
    const unsigned long long steps=std::stoull(steps_text,&used);
    if (used!=steps_text.size() || steps>10000000) throw std::invalid_argument("steps out of range");
    rdvl::two_link_acceleration(p,s);
    if (dt<=0 || !std::isfinite(dt*static_cast<double>(steps))) throw std::invalid_argument("invalid time range");
    std::cout << std::setprecision(17) << "time_s,q1_rad,q2_rad,w1_rad_s,w2_rad_s\n";
    for (unsigned long long i=0;i<=steps;++i) {
      std::cout << static_cast<double>(i)*dt << ',' << s.q1_rad << ',' << s.q2_rad
                << ',' << s.w1_rad_s << ',' << s.w2_rad_s << '\n';
      if (i<steps) s=rdvl::two_link_step(p,s,dt,method);
    }
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 2;
  }
}
