#pragma once
#include "fr3_hmfc/cartesian_reference.hpp"
#include <cmath>
#include <initializer_list>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace fr3_hmfc {
inline void declare_parameters(rclcpp_lifecycle::LifecycleNode& node,
                               std::initializer_list<const char*> names,
                               rclcpp::ParameterType type = rclcpp::PARAMETER_DOUBLE) {
  for (const auto* name : names)
    if (!node.has_parameter(name)) node.declare_parameter(name, type);
}

inline double number(const rclcpp_lifecycle::LifecycleNode& node, const char* name) {
  const double value = node.get_parameter(name).as_double();
  if (!std::isfinite(value)) throw std::invalid_argument(std::string(name) + " must be finite");
  return value;
}

inline double positive(const rclcpp_lifecycle::LifecycleNode& node, const char* name) {
  const double value = number(node, name);
  if (value <= 0) throw std::invalid_argument(std::string(name) + " must be positive");
  return value;
}

inline std::vector<double> joint_parameters(const rclcpp_lifecycle::LifecycleNode& node,
                                            const char* name, bool require_positive = false) {
  auto values = node.get_parameter(name).as_double_array();
  if (values.size() != 7 || std::any_of(values.begin(), values.end(), [require_positive](double value) {
        return !std::isfinite(value) || (require_positive && value <= 0);
      })) throw std::invalid_argument(std::string(name) + " must provide seven valid joint limits");
  return values;
}

inline CartesianMotion motion_parameters(const rclcpp_lifecycle::LifecycleNode& node) {
  return {positive(node, "duration_s"), positive(node, "motion_kp"), positive(node, "motion_kv"),
          number(node, "reference_x_m"), number(node, "travel_m")};
}
}  // namespace fr3_hmfc
