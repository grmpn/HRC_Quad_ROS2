#pragma once
#include <algorithm>
#include <cmath>

namespace hrc {
// All public ROS values are joint-side SI; offsets are rotor radians.
struct Calibration {
  double ratio, direction, offset;
  double position(double rotor) const { return direction * (rotor - offset) / ratio; }
  double velocity(double rotor) const { return direction * rotor / ratio; }
  double effort(double rotor) const { return direction * rotor * ratio; }
  double rotor_position(double joint) const { return offset + direction * ratio * joint; }
  double rotor_velocity(double joint) const { return direction * ratio * joint; }
  double rotor_effort(double joint) const { return direction * joint / ratio; }
  double rotor_gain(double joint) const { return joint / (ratio * ratio); }
};

// Budget each term separately to avoid cancellation hiding an excessive PD demand.
inline double torque_scale(double ff, double kp, double kd, double q_error,
                           double dq_error, double limit) {
  const double demand = std::abs(ff) + kp * std::abs(q_error) + kd * std::abs(dq_error);
  return demand > limit ? limit / demand : 1.0;
}
}  // namespace hrc
