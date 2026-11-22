#include <gz_ros2_control/gz_system_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Link.hh>
#include "fr3_hmfc/fic1_physics_time.hpp"
#include <franka/robot_state.h>
#include <realtime_tools/realtime_thread_safe_box.hpp>
#include <cstring>
#include <cmath>

namespace fr3_hmfc {
// The pinned controller_manager passes asynchronous /clock time into update().
// ResourceManager also substitutes /clock in read(); use the contact system's physics stamp.
class Fic1SevenHardware : public gz_ros2_control::GazeboSimSystemInterface {
 public:
  bool initSim(rclcpp::Node::SharedPtr& node, std::map<std::string, sim::Entity>& joints,
               const hardware_interface::HardwareInfo& info,
               sim::EntityComponentManager& ecm, unsigned int rate) override {
    loader_ = std::make_shared<pluginlib::ClassLoader<gz_ros2_control::GazeboSimSystemInterface>>(
        "gz_ros2_control", "gz_ros2_control::GazeboSimSystemInterface");
    wrapped_ = loader_->createSharedInstance("franka_gazebo_hardware/FrankaGazeboHardwareInterface");
    ecm_ = &ecm;
    link_ = ecm.EntityByComponents(gz::sim::components::Name("fr3_link0"), gz::sim::components::Link());
    if (link_ == gz::sim::kNullEntity) return false;
    if (!ecm.Component<Fic1PhysicsTime>(link_)) ecm.CreateComponent(link_, Fic1PhysicsTime(0));
    return wrapped_->initSim(node, joints, info, ecm, rate);
  }
  CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override {
    if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
      return CallbackReturn::ERROR;
    return wrapped_->on_init(info);
  }
  CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override {
    return wrapped_->on_configure(state);
  }
  CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override {
    return wrapped_->on_activate(state);
  }
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override {
    return wrapped_->on_deactivate(state);
  }
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    auto wrapped_states = wrapped_->export_state_interfaces();
    std::vector<hardware_interface::StateInterface> states;
    const std::array<std::string,6> names{"force.x","force.y","force.z","torque.x","torque.y","torque.z"};
    for (auto& state : wrapped_states) {
      if (state.get_name() == "fr3/robot_state") {
        const double pointer = state.get_optional().value();
        std::memcpy(&wrapped_box_, &pointer, sizeof(wrapped_box_));
        states.emplace_back("fr3", "robot_state", reinterpret_cast<double*>(&box_ptr_));
      } else if (state.get_prefix_name() == "fr3_tcp") {
        for (size_t i=0;i<names.size();++i)
          if (state.get_interface_name() == names[i]) states.emplace_back("fr3_tcp", names[i], &tcp_[i]);
      } else states.push_back(std::move(state));
    }
    states.emplace_back("fr3", "robot_time", &physics_time_);
    return states;
  }
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    return wrapped_->export_command_interfaces();
  }
  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string>& start, const std::vector<std::string>& stop) override {
    return wrapped_->perform_command_mode_switch(start, stop);
  }
  hardware_interface::return_type read(const rclcpp::Time&, const rclcpp::Duration& dt) override {
    physics_time_ = ecm_->Component<Fic1PhysicsTime>(link_)->Data();
    const auto result=wrapped_->read(rclcpp::Time(static_cast<int64_t>(std::llround(physics_time_*1e9)), RCL_ROS_TIME), dt);
    if (result != hardware_interface::return_type::OK || !wrapped_box_) return hardware_interface::return_type::ERROR;
    auto state=wrapped_box_->get();
    // Measured +Z contact yields -Z in this pinned Gazebo estimator (trial_03).
    // Normalize its wrench to libfranka's environment-on-robot convention.
    for (size_t i=0;i<6;++i) {
      state.O_F_ext_hat_K[i] *= -1;
      state.K_F_ext_hat_K[i] *= -1;
      tcp_[i]=state.K_F_ext_hat_K[i];
    }
    state.time=franka::Duration(static_cast<uint64_t>(std::llround(physics_time_*1000)));
    box_.set(state);
    return result;
  }
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& dt) override {
    return wrapped_->write(time, dt);
  }
 private:
  std::shared_ptr<pluginlib::ClassLoader<gz_ros2_control::GazeboSimSystemInterface>> loader_;
  std::shared_ptr<gz_ros2_control::GazeboSimSystemInterface> wrapped_;
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState>* wrapped_box_ = nullptr;
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState> box_;
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState>* box_ptr_ = &box_;
  std::array<double,6> tcp_{};
  double physics_time_ = 0;
  sim::EntityComponentManager* ecm_ = nullptr;
  sim::Entity link_ = gz::sim::kNullEntity;
};
}  // namespace fr3_hmfc
PLUGINLIB_EXPORT_CLASS(fr3_hmfc::Fic1SevenHardware, gz_ros2_control::GazeboSimSystemInterface)
