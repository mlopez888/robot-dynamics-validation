#pragma once
#include "rdvl/single_link.hpp"

namespace rdvl {
// q1 is absolute from downward; q2 is relative from link 1 to link 2.
struct TwoLinkParameters {
  double mass1_kg, mass2_kg;
  double length1_m, length2_m;
  double com1_m, com2_m;
  double inertia1_kg_m2, inertia2_kg_m2;
  double gravity_m_s2;
  double damping1_kg_m2_s, damping2_kg_m2_s;
};
struct TwoLinkState {
  double q1_rad, q2_rad;
  double w1_rad_s, w2_rad_s;
};
struct TwoLinkTerms {
  double m11, m12, m22; // M = [[m11,m12],[m12,m22]], kg m^2
  double c1, c2;         // Coriolis/centrifugal torques, N m
  double g1, g2;         // Gravity torques, N m
  double d1, d2;         // Viscous damping torques, N m
};
struct TwoLinkAcceleration { double a1_rad_s2, a2_rad_s2; };

// All functions reject invalid/nonfinite inputs with std::invalid_argument.
TwoLinkTerms two_link_terms(const TwoLinkParameters& p, const TwoLinkState& s);
TwoLinkAcceleration two_link_acceleration(const TwoLinkParameters& p, const TwoLinkState& s);
TwoLinkState two_link_step(const TwoLinkParameters& p, const TwoLinkState& s,
                           double dt_s, Integrator method);
}
