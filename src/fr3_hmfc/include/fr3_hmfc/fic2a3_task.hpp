#pragma once
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace fr3_hmfc {
constexpr double fic2a3_surface_origin_x = 0.45;
constexpr double fic2a3_pitch_reference = -1.5707963267948966;
constexpr int fic2a3_pitch_row = 5;

struct Fic2a3Pitch {
  double position, velocity, bias;
  Eigen::Vector3d angular_gradient;
};

inline Fic2a3Pitch fic2a3_pitch(const Eigen::Vector3d& axis,
    const Eigen::Vector3d& omega, const Eigen::Vector3d& angular_bias) {
  const double r2 = axis.x() * axis.x() + axis.z() * axis.z();
  if (!(r2 > 0.01)) throw std::runtime_error("Tool pitch projection near singularity");
  const Eigen::Vector3d rate = omega.cross(axis);
  const Eigen::Vector3d bias = angular_bias.cross(axis) + omega.cross(rate);
  const Eigen::Vector3d gradient(-axis.z() / r2, 0, axis.x() / r2);
  const double velocity = gradient.dot(rate);
  return {std::atan2(axis.z(), axis.x()), velocity,
    gradient.dot(bias) - 2 * (axis.x() * rate.x() + axis.z() * rate.z()) * velocity / r2,
    axis.cross(gradient)};
}
}  // namespace fr3_hmfc
