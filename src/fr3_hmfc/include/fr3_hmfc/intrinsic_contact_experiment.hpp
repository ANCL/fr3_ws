#pragma once
#include "fr3_hmfc/cartesian_reference.hpp"

namespace fr3_hmfc {
struct IntrinsicContactExperiment {
  double setpoint = 0, kick = 0, activation = 0, initial_position_error = 0;

  CartesianReference command(double t) const {
    if (t >= activation)
      return {setpoint, 0, 0};
    if (t < 1)
      return {0, 0, 0};
    auto reference = cartesian_reference({2, 0, 0, 0, setpoint-kick-initial_position_error}, t-1);
    if (kick != 0 && t > activation-0.4) {
      // End the velocity perturbation halfway through the transfer.
      // Only the configured initial position error creates a position jump.
      const auto pulse = cartesian_reference({0.8, 0, 0, 0, 2*kick}, t-(activation-0.4));
      reference.travel += pulse.travel;
      reference.velocity += pulse.velocity;
      reference.acceleration += pulse.acceleration;
    }
    return reference;
  }
};
}  // namespace fr3_hmfc
