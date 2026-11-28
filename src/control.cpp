#include "rdvl/control.hpp"
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <stdexcept>

namespace rdvl {
namespace {
void finite(std::initializer_list<double> values) {
  for (double v : values) if (!std::isfinite(v)) throw std::invalid_argument("nonfinite control value");
}
void validate(const SineReference& r) {
  finite({r.offset1_rad,r.offset2_rad,r.amplitude1_rad,r.amplitude2_rad,r.frequency_rad_s});
  if (r.frequency_rad_s < 0) throw std::invalid_argument("negative reference frequency");
}
void validate(const PDGains& g) {
  finite({g.kp1_nm_rad,g.kp2_nm_rad,g.kd1_nm_s_rad,g.kd2_nm_s_rad,g.limit1_nm,g.limit2_nm});
  if (g.kp1_nm_rad < 0 || g.kp2_nm_rad < 0 || g.kd1_nm_s_rad < 0 ||
      g.kd2_nm_s_rad < 0 || g.limit1_nm < 0 || g.limit2_nm < 0)
    throw std::invalid_argument("negative gain or torque limit");
}
}
ReferenceState control_reference(const SineReference& r, double time_s) {
  validate(r);
  finite({time_s});
  if (time_s < 0) throw std::invalid_argument("negative time");
  const double phase = r.frequency_rad_s*time_s;
  finite({phase});
  const double s = std::sin(phase), c = std::cos(phase);
  const ReferenceState out{r.offset1_rad+r.amplitude1_rad*s,
                           r.offset2_rad+r.amplitude2_rad*s,
                           r.amplitude1_rad*r.frequency_rad_s*c,
                           r.amplitude2_rad*r.frequency_rad_s*c};
  finite({out.q1_rad,out.q2_rad,out.w1_rad_s,out.w2_rad_s});
  return out;
}
AppliedTorque pd_torque(const PDGains& g, const TwoLinkState& s, const ReferenceState& r) {
  validate(g);
  finite({s.q1_rad,s.q2_rad,s.w1_rad_s,s.w2_rad_s,
          r.q1_rad,r.q2_rad,r.w1_rad_s,r.w2_rad_s});
  const double raw1 = g.kp1_nm_rad*(r.q1_rad-s.q1_rad)+g.kd1_nm_s_rad*(r.w1_rad_s-s.w1_rad_s);
  const double raw2 = g.kp2_nm_rad*(r.q2_rad-s.q2_rad)+g.kd2_nm_s_rad*(r.w2_rad_s-s.w2_rad_s);
  finite({raw1,raw2});
  return {std::clamp(raw1,-g.limit1_nm,g.limit1_nm),
          std::clamp(raw2,-g.limit2_nm,g.limit2_nm)};
}
TwoLinkAcceleration controlled_acceleration(const TwoLinkParameters& p,
                                            const TwoLinkState& s,
                                            const AppliedTorque& torque) {
  finite({torque.tau1_nm,torque.tau2_nm});
  const auto t = two_link_terms(p,s);
  const double determinant = t.m11*t.m22-t.m12*t.m12;
  if (!std::isfinite(determinant) || determinant <= 0)
    throw std::invalid_argument("singular controlled mass matrix");
  const double f1 = torque.tau1_nm-t.c1-t.g1-t.d1;
  const double f2 = torque.tau2_nm-t.c2-t.g2-t.d2;
  const TwoLinkAcceleration a{(t.m22*f1-t.m12*f2)/determinant,
                              (t.m11*f2-t.m12*f1)/determinant};
  finite({a.a1_rad_s2,a.a2_rad_s2});
  return a;
}
TwoLinkState controlled_step(const TwoLinkParameters& p, const PDGains& gains,
                             const SineReference& reference, const TwoLinkState& state,
                             double time_s, double dt_s, Integrator method) {
  validate(gains);
  validate(reference);
  finite({time_s,dt_s});
  if (time_s < 0 || dt_s <= 0) throw std::invalid_argument("invalid controlled step time");
  auto field = [&](const TwoLinkState& s, double t) {
    const auto r = control_reference(reference,t);
    const auto torque = pd_torque(gains,s,r);
    const auto a = controlled_acceleration(p,s,torque);
    return TwoLinkState{s.w1_rad_s,s.w2_rad_s,a.a1_rad_s2,a.a2_rad_s2};
  };
  auto offset = [](const TwoLinkState& s, const TwoLinkState& d, double scale) {
    return TwoLinkState{s.q1_rad+scale*d.q1_rad,s.q2_rad+scale*d.q2_rad,
                        s.w1_rad_s+scale*d.w1_rad_s,s.w2_rad_s+scale*d.w2_rad_s};
  };
  TwoLinkState out{};
  if (method == Integrator::SemiImplicitEuler) {
    const auto d = field(state,time_s);
    out.w1_rad_s=state.w1_rad_s+dt_s*d.w1_rad_s;
    out.w2_rad_s=state.w2_rad_s+dt_s*d.w2_rad_s;
    out.q1_rad=state.q1_rad+dt_s*out.w1_rad_s;
    out.q2_rad=state.q2_rad+dt_s*out.w2_rad_s;
  } else if (method == Integrator::RK4) {
    const auto a=field(state,time_s);
    const auto b=field(offset(state,a,dt_s/2),time_s+dt_s/2);
    const auto c=field(offset(state,b,dt_s/2),time_s+dt_s/2);
    const auto d=field(offset(state,c,dt_s),time_s+dt_s);
    out={state.q1_rad+dt_s/6*(a.q1_rad+2*b.q1_rad+2*c.q1_rad+d.q1_rad),
         state.q2_rad+dt_s/6*(a.q2_rad+2*b.q2_rad+2*c.q2_rad+d.q2_rad),
         state.w1_rad_s+dt_s/6*(a.w1_rad_s+2*b.w1_rad_s+2*c.w1_rad_s+d.w1_rad_s),
         state.w2_rad_s+dt_s/6*(a.w2_rad_s+2*b.w2_rad_s+2*c.w2_rad_s+d.w2_rad_s)};
  } else throw std::invalid_argument("unknown controlled integrator");
  finite({out.q1_rad,out.q2_rad,out.w1_rad_s,out.w2_rad_s});
  return out;
}
}
