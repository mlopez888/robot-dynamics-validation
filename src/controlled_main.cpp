#include "rdvl/control.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
  try {
    if (argc != 30) throw std::invalid_argument("usage: controlled_two_link euler|rk4 m1 m2 l1 l2 r1 r2 I1 I2 g b1 b2 q1 q2 w1 w2 kp1 kp2 kd1 kd2 limit1 limit2 offset1 offset2 amplitude1 amplitude2 frequency dt steps");
    const std::string name=argv[1];
    rdvl::Integrator method;
    if (name=="euler") method=rdvl::Integrator::SemiImplicitEuler;
    else if (name=="rk4") method=rdvl::Integrator::RK4;
    else throw std::invalid_argument("method must be euler or rk4");
    auto number=[](const char* value) {
      std::size_t used=0;
      const std::string source=value;
      double x=std::stod(source,&used);
      if (used!=source.size() || !std::isfinite(x)) throw std::invalid_argument("invalid number");
      return x;
    };
    rdvl::TwoLinkParameters p{number(argv[2]),number(argv[3]),number(argv[4]),number(argv[5]),
      number(argv[6]),number(argv[7]),number(argv[8]),number(argv[9]),number(argv[10]),
      number(argv[11]),number(argv[12])};
    rdvl::TwoLinkState s{number(argv[13]),number(argv[14]),number(argv[15]),number(argv[16])};
    rdvl::PDGains gains{number(argv[17]),number(argv[18]),number(argv[19]),number(argv[20]),
                        number(argv[21]),number(argv[22])};
    rdvl::SineReference ref{number(argv[23]),number(argv[24]),number(argv[25]),
                            number(argv[26]),number(argv[27])};
    const double dt=number(argv[28]);
    const std::string count_text=argv[29];
    if (count_text.empty() || count_text[0]=='-') throw std::invalid_argument("negative steps");
    std::size_t used=0;
    const auto steps=std::stoull(count_text,&used);
    if (used!=count_text.size() || steps>10000000) throw std::invalid_argument("steps out of range");
    if (dt<=0 || !std::isfinite(dt*static_cast<double>(steps))) throw std::invalid_argument("invalid time range");
    // Validate all inputs before emitting any CSV.
    rdvl::controlled_acceleration(p,s,rdvl::pd_torque(gains,s,rdvl::control_reference(ref,0)));
    std::cout << std::setprecision(17)
              << "time_s,q1_ref_rad,q2_ref_rad,w1_ref_rad_s,w2_ref_rad_s,"
                 "q1_rad,q2_rad,w1_rad_s,w2_rad_s,e1_rad,e2_rad,tau1_nm,tau2_nm\n";
    for (unsigned long long i=0;i<=steps;++i) {
      const double t=static_cast<double>(i)*dt;
      const auto target=rdvl::control_reference(ref,t);
      const auto torque=rdvl::pd_torque(gains,s,target);
      std::cout << t << ',' << target.q1_rad << ',' << target.q2_rad << ','
                << target.w1_rad_s << ',' << target.w2_rad_s << ','
                << s.q1_rad << ',' << s.q2_rad << ',' << s.w1_rad_s << ',' << s.w2_rad_s << ','
                << target.q1_rad-s.q1_rad << ',' << target.q2_rad-s.q2_rad << ','
                << torque.tau1_nm << ',' << torque.tau2_nm << '\n';
      if (i<steps) s=rdvl::controlled_step(p,gains,ref,s,t,dt,method);
    }
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 2;
  }
}
