#pragma once
#include <cstring>
#include <franka_hardware/model.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>
#include <semantic_components/semantic_component_interface.hpp>

namespace fr3_hmfc {
// The pinned FrankaRobotModel hides refreshRobotState behind a wall-time cache.
// Bind the same official ABI and take one explicit, nonblocking snapshot per cycle.
class FrankaSnapshot : public semantic_components::SemanticComponentInterface<franka_hardware::Model> {
 public:
  FrankaSnapshot() : SemanticComponentInterface("fr3/robot_model", 2) {
    interface_names_ = {"fr3/robot_model", "fr3/robot_state"};
  }
  void bind(std::vector<hardware_interface::LoanedStateInterface>& interfaces) {
    if (!assign_loaned_state_interfaces(interfaces)) throw std::runtime_error("Missing Franka interfaces");
    for (const auto& ref : state_interfaces_) {
      const auto value = ref.get().get_optional().value();
      if (ref.get().get_name() == "fr3/robot_model") std::memcpy(&model, &value, sizeof(model));
      if (ref.get().get_name() == "fr3/robot_state") std::memcpy(&box_, &value, sizeof(box_));
    }
    if (!model || !box_) throw std::runtime_error("Null Franka interface pointers");
  }
  franka::RobotState sample() const {
    const auto state = box_->try_get();
    if (!state) throw std::runtime_error("Franka state snapshot busy");
    return *state;
  }
  franka_hardware::Model* model = nullptr;
 private:
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState>* box_ = nullptr;
};
}  // namespace fr3_hmfc
