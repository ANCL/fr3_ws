#pragma once
#include <algorithm>

namespace fr3_hmfc {
struct CartesianMotion {
  double duration, kp, kv, reference_x, travel;
};

inline double smooth(double t) {
  const double s = std::clamp(t, 0.0, 1.0);
  return s*s*s*(10+s*(-15+6*s));
}

struct CartesianReference {
  double travel, velocity, acceleration;
};

inline CartesianReference cartesian_reference(const CartesianMotion& motion, double t) {
  const double s = std::clamp(t / motion.duration, 0.0, 1.0);
  return {motion.travel * smooth(s),
          30 * motion.travel / motion.duration * s*s*(1-s)*(1-s),
          60 * motion.travel / (motion.duration*motion.duration) * s*(1-s)*(1-2*s)};
}
}  // namespace fr3_hmfc
