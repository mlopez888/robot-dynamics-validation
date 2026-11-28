#include "rdvl/control.hpp"
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>

namespace {
constexpr unsigned long long seed = 0x5EED2026ULL;
double dot(const std::array<double,2>& a, const std::array<double,2>& b) {
  return a[0]*b[0]+a[1]*b[1];
}
void near(double actual, double expected, double scale, const char* name) {
  if (!std::isfinite(actual) || std::abs(actual-expected)>scale)
    throw std::runtime_error(name);
}
}

int main() {
  std::mt19937_64 rng(seed);
  std::uniform_real_distribution<double> mass(.5,2.0), length(.5,1.5);
  std::uniform_real_distribution<double> fraction(.2,.8), inertia(.02,.2);
  std::uniform_real_distribution<double> angle(-3,3), speed(-2,2);
  std::uniform_real_distribution<double> gravity(0,12), damping(0,.3);
  std::uniform_real_distribution<double> gain(0,50), derivative_gain(0,10), limit(0,5);
  for (int i=0;i<128;++i) {
    rdvl::TwoLinkParameters p{mass(rng),mass(rng),length(rng),length(rng),0,0,
                              inertia(rng),inertia(rng),gravity(rng),damping(rng),damping(rng)};
    p.com1_m=p.length1_m*fraction(rng);
    p.com2_m=p.length2_m*fraction(rng);
    if (i%11==0) p.damping1_kg_m2_s=p.damping2_kg_m2_s=0;
    if (i%23==0) p.gravity_m_s2=0;
    if (i%29==0) { p.com1_m=0; p.com2_m=p.length2_m; }
    const rdvl::TwoLinkState s{angle(rng),angle(rng),speed(rng),speed(rng)};
    rdvl::PDGains gains{gain(rng),gain(rng),derivative_gain(rng),derivative_gain(rng),
                        limit(rng),limit(rng)};
    if (i%17==0) gains.limit1_nm=0;
    const rdvl::ReferenceState ref{angle(rng),angle(rng),speed(rng),speed(rng)};
    try {
      const auto t=rdvl::two_link_terms(p,s);
      const double a=s.q1_rad+s.q2_rad;
      // Build the kinetic metric from COM velocity Jacobians, rather than the
      // expanded mass-matrix expressions in the simulator.
      const std::array<double,2> j10{p.com1_m*std::cos(s.q1_rad),p.com1_m*std::sin(s.q1_rad)};
      const std::array<double,2> j20{p.length1_m*std::cos(s.q1_rad)+p.com2_m*std::cos(a),
                                     p.length1_m*std::sin(s.q1_rad)+p.com2_m*std::sin(a)};
      const std::array<double,2> j21{p.com2_m*std::cos(a),p.com2_m*std::sin(a)};
      const double m11=p.mass1_kg*dot(j10,j10)+p.mass2_kg*dot(j20,j20)
                       +p.inertia1_kg_m2+p.inertia2_kg_m2;
      const double m12=p.mass2_kg*dot(j20,j21)+p.inertia2_kg_m2;
      const double m21=p.mass2_kg*dot(j21,j20)+p.inertia2_kg_m2;
      const double m22=p.mass2_kg*dot(j21,j21)+p.inertia2_kg_m2;
      near(m12,m21,1e-12,"mass matrix symmetry");
      near(t.m11,m11,1e-11,"mass matrix M11");
      near(t.m12,m12,1e-11,"mass matrix M12");
      near(t.m22,m22,1e-11,"mass matrix M22");
      if (!(t.m11>0 && t.m11*t.m22-t.m12*t.m12>1e-10))
        throw std::runtime_error("mass matrix not positive definite");
      const auto acc=rdvl::two_link_acceleration(p,s);
      if (!std::isfinite(acc.a1_rad_s2) || !std::isfinite(acc.a2_rad_s2))
        throw std::runtime_error("nonfinite acceleration");
      const auto tau=rdvl::pd_torque(gains,s,ref);
      if (std::abs(tau.tau1_nm)>gains.limit1_nm+1e-12 ||
          std::abs(tau.tau2_nm)>gains.limit2_nm+1e-12 ||
          (gains.limit1_nm==0 && tau.tau1_nm!=0))
        throw std::runtime_error("applied torque exceeds bound");
    } catch (const std::exception& e) {
      std::cerr << std::setprecision(17) << "seed=" << seed << " case=" << i
                << " m1=" << p.mass1_kg << " m2=" << p.mass2_kg
                << " l1=" << p.length1_m << " l2=" << p.length2_m
                << " r1=" << p.com1_m << " r2=" << p.com2_m
                << " I1=" << p.inertia1_kg_m2 << " I2=" << p.inertia2_kg_m2
                << " g=" << p.gravity_m_s2 << " b1=" << p.damping1_kg_m2_s
                << " b2=" << p.damping2_kg_m2_s << " q1=" << s.q1_rad
                << " q2=" << s.q2_rad << " w1=" << s.w1_rad_s
                << " w2=" << s.w2_rad_s << " kp1=" << gains.kp1_nm_rad
                << " kp2=" << gains.kp2_nm_rad << " kd1=" << gains.kd1_nm_s_rad
                << " kd2=" << gains.kd2_nm_s_rad << " limit1=" << gains.limit1_nm
                << " limit2=" << gains.limit2_nm << " qref1=" << ref.q1_rad
                << " qref2=" << ref.q2_rad << " wref1=" << ref.w1_rad_s
                << " wref2=" << ref.w2_rad_s << " error=" << e.what() << '\n';
      return 1;
    }
  }
  std::cout << "seeded_dynamics_tests passed seed=" << seed << " cases=128\n";
}
