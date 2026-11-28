#pragma once
#include "rdvl/two_link.hpp"

namespace rdvl {
struct PDGains {
  double kp1_nm_rad, kp2_nm_rad;
  double kd1_nm_s_rad, kd2_nm_s_rad;
  double limit1_nm, limit2_nm;
};
// q_ref_i(t) = offset_i + amplitude_i sin(frequency*t).
struct SineReference {
  double offset1_rad, offset2_rad;
  double amplitude1_rad, amplitude2_rad;
  double frequency_rad_s;
};
struct ReferenceState {
  double q1_rad, q2_rad, w1_rad_s, w2_rad_s;
};
struct AppliedTorque { double tau1_nm, tau2_nm; };

ReferenceState control_reference(const SineReference& reference, double time_s);
AppliedTorque pd_torque(const PDGains& gains, const TwoLinkState& state,
                        const ReferenceState& reference);
TwoLinkAcceleration controlled_acceleration(const TwoLinkParameters& model,
                                            const TwoLinkState& state,
                                            const AppliedTorque& torque);
TwoLinkState controlled_step(const TwoLinkParameters& model, const PDGains& gains,
                             const SineReference& reference, const TwoLinkState& state,
                             double time_s, double dt_s, Integrator method);
}
