#pragma once
#include <Eigen/Core>
#include <cmath>

namespace fr3_hmfc {
inline constexpr double ac1e2_sector_deg = 20.5;
inline const double ac1e2_sector = ac1e2_sector_deg * std::acos(-1.0)/180.0;

inline double ac1e2_rate(double theta, double gain, double force_ratio,
                         const Eigen::Vector2d& position_error,
                         const Eigen::Vector2d& velocity_error) {
  static const double lambda = 11-std::sqrt(96.0);
  const Eigen::Vector2d tangent(std::cos(theta), std::sin(theta));
  const double rate = gain * force_ratio * tangent.dot(velocity_error + lambda*position_error);
  if ((theta <= -ac1e2_sector && rate < 0) || (theta >= ac1e2_sector && rate > 0)) return 0;
  return rate;
}
}  // namespace fr3_hmfc
