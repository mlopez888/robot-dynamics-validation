#include "rdvl/control.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

void near(double a,double b,const char* why) {
  if (std::abs(a-b)>1e-12) throw std::runtime_error(why);
}
template<class F> void rejects(F f) {
  try { f(); } catch (const std::invalid_argument&) { return; }
  throw std::runtime_error("expected invalid_argument");
}
int main() {
  try {
    const rdvl::SineReference ref{.2,-.3,.5,.25,2};
    const auto at0=rdvl::control_reference(ref,0);
    near(at0.q1_rad,.2,"reference q1 at zero"); near(at0.q2_rad,-.3,"reference q2 at zero");
    near(at0.w1_rad_s,1,"reference w1 at zero"); near(at0.w2_rad_s,.5,"reference w2 at zero");
    const auto atquarter=rdvl::control_reference(ref,std::acos(-1.)/4);
    near(atquarter.q1_rad,.7,"reference q1 peak"); near(atquarter.q2_rad,-.05,"reference q2 peak");
    near(atquarter.w1_rad_s,0,"reference w1 peak");
    const rdvl::PDGains gains{10,12,2,3,5,4};
    const rdvl::TwoLinkState same{at0.q1_rad,at0.q2_rad,at0.w1_rad_s,at0.w2_rad_s};
    const auto zero=rdvl::pd_torque(gains,same,at0);
    near(zero.tau1_nm,0,"zero error shoulder"); near(zero.tau2_nm,0,"zero error elbow");
    const auto positive=rdvl::pd_torque(gains,{-.1,-.3,1,.5},at0);
    near(positive.tau1_nm,3,"positive shoulder direction");
    const auto clipped=rdvl::pd_torque(gains,{-10,10,-10,10},at0);
    near(clipped.tau1_nm,5,"upper saturation"); near(clipped.tau2_nm,-4,"lower saturation");
    const rdvl::TwoLinkParameters model{1,1,1,1,.5,.5,1./12,1./12,0,0,0};
    const rdvl::TwoLinkState rest{0,0,0,0};
    const auto applied=rdvl::controlled_acceleration(model,rest,{1,0});
    // At aligned pose M=[[8/3,5/6],[5/6,1/3]], so M^-1*[1,0]=[12/7,-30/7].
    near(applied.a1_rad_s2,12./7,"controlled shoulder acceleration");
    near(applied.a2_rad_s2,-30./7,"coupled elbow acceleration");
    const auto free=rdvl::controlled_acceleration(model,rest,{0,0});
    near(free.a1_rad_s2,0,"zero torque shoulder acceleration");
    near(free.a2_rad_s2,0,"zero torque elbow acceleration");
    const rdvl::SineReference constant{0,0,0,0,0};
    for (auto method : {rdvl::Integrator::SemiImplicitEuler,rdvl::Integrator::RK4}) {
      const auto still=rdvl::controlled_step(model,gains,constant,rest,0,.01,method);
      near(still.q1_rad,0,"equilibrium q1"); near(still.q2_rad,0,"equilibrium q2");
      near(still.w1_rad_s,0,"equilibrium w1"); near(still.w2_rad_s,0,"equilibrium w2");
    }
    const rdvl::SineReference target{.1,0,0,0,0};
    const auto euler=rdvl::controlled_step(model,gains,target,rest,0,.01,rdvl::Integrator::SemiImplicitEuler);
    near(euler.w1_rad_s,.01*12./7,"Euler controlled w1");
    near(euler.w2_rad_s,-.01*30./7,"Euler controlled w2");
    near(euler.q1_rad,.01*euler.w1_rad_s,"Euler controlled q1");
    const auto rk=rdvl::controlled_step(model,gains,target,rest,0,.01,rdvl::Integrator::RK4);
    if (!(rk.q1_rad > 0 && rk.q1_rad < euler.q1_rad))
      throw std::runtime_error("RK4 stage control behavior");
    const rdvl::PDGains tight{100,100,0,0,.5,.25};
    const rdvl::SineReference far{1,-1,0,0,0};
    const auto bounded=rdvl::controlled_step(model,tight,far,rest,0,.01,
                                              rdvl::Integrator::SemiImplicitEuler);
    const auto expected=rdvl::controlled_acceleration(model,rest,{.5,-.25});
    near(bounded.w1_rad_s,.01*expected.a1_rad_s2,"bounded shoulder update");
    near(bounded.w2_rad_s,.01*expected.a2_rad_s2,"bounded elbow update");
    const auto unwrap=rdvl::pd_torque({1,0,0,0,100,0},{7,0,0,0},{0,0,0,0});
    near(unwrap.tau1_nm,-7,"continuous unwrapped error");
    const rdvl::SineReference moving{0,0,.1,0,2};
    const rdvl::PDGains position_only{10,0,0,0,100,0};
    const auto start_e=rdvl::controlled_step(model,position_only,moving,rest,0,.1,
                                             rdvl::Integrator::SemiImplicitEuler);
    const auto start_r=rdvl::controlled_step(model,position_only,moving,rest,0,.1,
                                             rdvl::Integrator::RK4);
    near(start_e.q1_rad,0,"Euler uses start-time reference");
    if (!(start_r.q1_rad>0 && start_r.w1_rad_s>0))
      throw std::runtime_error("RK4 reevaluates reference at stage times");
    rejects([&]{ rdvl::control_reference({0,0,0,0,-1},0); });
    rejects([&]{ rdvl::control_reference(moving,-.1); });
    rejects([&]{ rdvl::control_reference(moving,std::numeric_limits<double>::infinity()); });
    rejects([&]{ rdvl::pd_torque({-1,0,0,0,1,1},rest,at0); });
    rejects([&]{ rdvl::pd_torque({1,1,1,1,-1,1},rest,at0); });
    rejects([&]{ rdvl::pd_torque(gains,{NAN,0,0,0},at0); });
    rejects([&]{ rdvl::controlled_acceleration(model,rest,{NAN,0}); });
    rejects([&]{ rdvl::controlled_step(model,gains,constant,rest,0,0,rdvl::Integrator::RK4); });
    rejects([&]{ rdvl::controlled_step(model,gains,constant,rest,0,.1,
                                      static_cast<rdvl::Integrator>(99)); });
    auto bad_model=model; bad_model.mass1_kg=0;
    rejects([&]{ rdvl::controlled_step(bad_model,gains,constant,rest,0,.1,rdvl::Integrator::RK4); });
    std::cout << "control_tests passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
