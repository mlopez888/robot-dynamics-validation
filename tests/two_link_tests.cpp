#include "rdvl/two_link.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void check(bool ok, const char* msg) { if (!ok) throw std::runtime_error(msg); }
void near(double a, double b, double tol, const char* msg) { check(std::abs(a-b)<tol,msg); }
template<class F> void rejects(F f) {
  try { f(); } catch (const std::invalid_argument&) { return; }
  throw std::runtime_error("expected invalid_argument");
}
}
int main() {
  try {
    rdvl::TwoLinkParameters p{1,1,1,1,.5,.5,1./12,1./12,10,2,3};
    const rdvl::TwoLinkState s{0,0,2,3};
    const auto t=rdvl::two_link_terms(p,s);
    near(t.m11,8./3,1e-14,"M11 aligned");
    near(t.m12,5./6,1e-14,"M12 aligned");
    near(t.m22,1./3,1e-14,"M22 aligned");
    near(t.c1,0,1e-14,"C1 aligned"); near(t.c2,0,1e-14,"C2 aligned");
    near(t.g1,0,1e-14,"G1 downward"); near(t.g2,0,1e-14,"G2 downward");
    near(t.d1,4,1e-14,"D1"); near(t.d2,9,1e-14,"D2");
    const double pi=std::acos(-1.0);
    const auto bent=rdvl::two_link_terms(p,{0,pi/2,2,3});
    near(bent.m11,5./3,1e-14,"M11 bent");
    near(bent.m12,1./3,1e-14,"M12 bent");
    near(bent.c1,-10.5,1e-14,"C1 bent"); near(bent.c2,2,1e-14,"C2 bent");
    near(bent.g1,5,1e-14,"G1 bent"); near(bent.g2,5,1e-14,"G2 bent");
    const auto horizontal=rdvl::two_link_terms(p,{pi/2,0,0,0});
    near(horizontal.g1,20,1e-14,"G1 horizontal"); near(horizontal.g2,5,1e-14,"G2 horizontal");
    const auto a=rdvl::two_link_acceleration(p,{0,pi/2,2,3});
    near(bent.m11*a.a1_rad_s2+bent.m12*a.a2_rad_s2+bent.c1+bent.g1+bent.d1,0,1e-12,"first equation residual");
    near(bent.m12*a.a1_rad_s2+bent.m22*a.a2_rad_s2+bent.c2+bent.g2+bent.d2,0,1e-12,"second equation residual");
    const rdvl::TwoLinkState rest{0,0,0,0};
    for (auto method : {rdvl::Integrator::SemiImplicitEuler,rdvl::Integrator::RK4}) {
      const auto z=rdvl::two_link_step(p,rest,.1,method);
      near(z.q1_rad,0,1e-14,"rest q1"); near(z.q2_rad,0,1e-14,"rest q2");
      near(z.w1_rad_s,0,1e-14,"rest w1"); near(z.w2_rad_s,0,1e-14,"rest w2");
      rejects([&]{ rdvl::two_link_step(p,rest,0,method); });
      rejects([&]{ rdvl::two_link_step(p,rest,std::numeric_limits<double>::infinity(),method); });
    }
    const auto e=rdvl::two_link_step(p,{0,pi/2,2,3},.01,rdvl::Integrator::SemiImplicitEuler);
    near(e.w1_rad_s,2+.01*a.a1_rad_s2,1e-14,"Euler w1");
    near(e.w2_rad_s,3+.01*a.a2_rad_s2,1e-14,"Euler w2");
    near(e.q1_rad,.01*e.w1_rad_s,1e-14,"Euler q1");
    near(e.q2_rad,pi/2+.01*e.w2_rad_s,1e-14,"Euler q2");
    const auto r=rdvl::two_link_step(p,{0,pi/2,2,3},.0001,rdvl::Integrator::RK4);
    near(r.q1_rad,.0002,1e-6,"RK4 initial q1 slope");
    near(r.q2_rad,pi/2+.0003,1e-6,"RK4 initial q2 slope");
    near(r.w1_rad_s,2+.0001*a.a1_rad_s2,1e-5,"RK4 initial w1 slope");
    near(r.w2_rad_s,3+.0001*a.a2_rad_s2,1e-5,"RK4 initial w2 slope");
    auto bad=p; bad.mass1_kg=0; rejects([&]{ rdvl::two_link_terms(bad,rest); });
    bad=p; bad.com2_m=2; rejects([&]{ rdvl::two_link_terms(bad,rest); });
    bad=p; bad.inertia1_kg_m2=-1; rejects([&]{ rdvl::two_link_terms(bad,rest); });
    bad=p; bad.damping2_kg_m2_s=-1; rejects([&]{ rdvl::two_link_terms(bad,rest); });
    bad=p; bad.gravity_m_s2=NAN; rejects([&]{ rdvl::two_link_terms(bad,rest); });
    bad=p; bad.com1_m=0; bad.inertia1_kg_m2=0; rejects([&]{ rdvl::two_link_terms(bad,rest); });
    rejects([&]{ rdvl::two_link_terms(p,{NAN,0,0,0}); });
    rejects([&]{ rdvl::two_link_step(p,rest,.1,static_cast<rdvl::Integrator>(99)); });
    // Regression: the original single-link overload remains callable and unchanged.
    near(rdvl::acceleration({2,1,10,0},{std::asin(.5),1}),-5,1e-14,"single-link API regression");
    std::cout << "two_link_tests passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
