#include "rdvl/two_link.hpp"
#include <cmath>
#include <initializer_list>
#include <stdexcept>

namespace rdvl {
namespace {
void validate(const TwoLinkParameters& p, const TwoLinkState& s) {
  if (!std::isfinite(p.mass1_kg) || p.mass1_kg <= 0 ||
      !std::isfinite(p.mass2_kg) || p.mass2_kg <= 0 ||
      !std::isfinite(p.length1_m) || p.length1_m <= 0 ||
      !std::isfinite(p.length2_m) || p.length2_m <= 0 ||
      !std::isfinite(p.com1_m) || p.com1_m < 0 || p.com1_m > p.length1_m ||
      !std::isfinite(p.com2_m) || p.com2_m < 0 || p.com2_m > p.length2_m ||
      !std::isfinite(p.inertia1_kg_m2) || p.inertia1_kg_m2 < 0 ||
      !std::isfinite(p.inertia2_kg_m2) || p.inertia2_kg_m2 < 0 ||
      !std::isfinite(p.gravity_m_s2) || p.gravity_m_s2 < 0 ||
      !std::isfinite(p.damping1_kg_m2_s) || p.damping1_kg_m2_s < 0 ||
      !std::isfinite(p.damping2_kg_m2_s) || p.damping2_kg_m2_s < 0 ||
      !std::isfinite(s.q1_rad) || !std::isfinite(s.q2_rad) ||
      !std::isfinite(s.w1_rad_s) || !std::isfinite(s.w2_rad_s) ||
      !(p.inertia1_kg_m2 + p.mass1_kg*p.com1_m*p.com1_m > 0) ||
      !(p.inertia2_kg_m2 + p.mass2_kg*p.com2_m*p.com2_m > 0))
    throw std::invalid_argument("invalid two-link parameters or state");
}
void finite(double x) { if (!std::isfinite(x)) throw std::invalid_argument("nonfinite two-link dynamics"); }
struct Derivative { double q1,q2,w1,w2; };
Derivative derivative(const TwoLinkParameters& p, const TwoLinkState& s) {
  const auto a = two_link_acceleration(p,s);
  return {s.w1_rad_s,s.w2_rad_s,a.a1_rad_s2,a.a2_rad_s2};
}
TwoLinkState offset(const TwoLinkState& s, const Derivative& k, double h) {
  return {s.q1_rad+h*k.q1,s.q2_rad+h*k.q2,s.w1_rad_s+h*k.w1,s.w2_rad_s+h*k.w2};
}
}
TwoLinkTerms two_link_terms(const TwoLinkParameters& p, const TwoLinkState& s) {
  validate(p,s);
  const double m2lr = p.mass2_kg*p.length1_m*p.com2_m;
  const double k = m2lr*std::cos(s.q2_rad);
  const double h = m2lr*std::sin(s.q2_rad);
  TwoLinkTerms t{
    p.inertia1_kg_m2+p.inertia2_kg_m2+p.mass1_kg*p.com1_m*p.com1_m+
      p.mass2_kg*(p.length1_m*p.length1_m+p.com2_m*p.com2_m)+2*k,
    p.inertia2_kg_m2+p.mass2_kg*p.com2_m*p.com2_m+k,
    p.inertia2_kg_m2+p.mass2_kg*p.com2_m*p.com2_m,
    -h*(2*s.w1_rad_s*s.w2_rad_s+s.w2_rad_s*s.w2_rad_s), h*s.w1_rad_s*s.w1_rad_s,
    (p.mass1_kg*p.com1_m+p.mass2_kg*p.length1_m)*p.gravity_m_s2*std::sin(s.q1_rad)+
      p.mass2_kg*p.com2_m*p.gravity_m_s2*std::sin(s.q1_rad+s.q2_rad),
    p.mass2_kg*p.com2_m*p.gravity_m_s2*std::sin(s.q1_rad+s.q2_rad),
    p.damping1_kg_m2_s*s.w1_rad_s,p.damping2_kg_m2_s*s.w2_rad_s
  };
  for (double x : {t.m11,t.m12,t.m22,t.c1,t.c2,t.g1,t.g2,t.d1,t.d2}) finite(x);
  return t;
}
TwoLinkAcceleration two_link_acceleration(const TwoLinkParameters& p, const TwoLinkState& s) {
  const auto t = two_link_terms(p,s);
  const double det = t.m11*t.m22-t.m12*t.m12;
  if (!std::isfinite(det) || det <= 0) throw std::invalid_argument("singular two-link mass matrix");
  const double f1 = -t.c1-t.g1-t.d1, f2 = -t.c2-t.g2-t.d2;
  TwoLinkAcceleration a{(t.m22*f1-t.m12*f2)/det,(-t.m12*f1+t.m11*f2)/det};
  finite(a.a1_rad_s2); finite(a.a2_rad_s2);
  return a;
}
TwoLinkState two_link_step(const TwoLinkParameters& p, const TwoLinkState& s,
                           double dt_s, Integrator method) {
  validate(p,s);
  if (!std::isfinite(dt_s) || dt_s <= 0) throw std::invalid_argument("dt must be positive and finite");
  TwoLinkState out{};
  if (method == Integrator::SemiImplicitEuler) {
    const auto a = two_link_acceleration(p,s);
    out.w1_rad_s=s.w1_rad_s+dt_s*a.a1_rad_s2;
    out.w2_rad_s=s.w2_rad_s+dt_s*a.a2_rad_s2;
    out.q1_rad=s.q1_rad+dt_s*out.w1_rad_s;
    out.q2_rad=s.q2_rad+dt_s*out.w2_rad_s;
  } else if (method == Integrator::RK4) {
    const auto a=derivative(p,s);
    const auto b=derivative(p,offset(s,a,dt_s/2));
    const auto c=derivative(p,offset(s,b,dt_s/2));
    const auto d=derivative(p,offset(s,c,dt_s));
    out={s.q1_rad+dt_s/6*(a.q1+2*b.q1+2*c.q1+d.q1),
         s.q2_rad+dt_s/6*(a.q2+2*b.q2+2*c.q2+d.q2),
         s.w1_rad_s+dt_s/6*(a.w1+2*b.w1+2*c.w1+d.w1),
         s.w2_rad_s+dt_s/6*(a.w2+2*b.w2+2*c.w2+d.w2)};
  } else throw std::invalid_argument("unknown integrator");
  for (double x : {out.q1_rad,out.q2_rad,out.w1_rad_s,out.w2_rad_s}) finite(x);
  return out;
}
}
