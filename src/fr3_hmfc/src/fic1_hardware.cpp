#include <gz_ros2_control/gz_system_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Link.hh>
#include "fr3_hmfc/fic1_physics_time.hpp"

namespace fr3_hmfc {
// The pinned controller_manager passes asynchronous /clock time into update().
// ResourceManager also substitutes /clock in read(); use the contact system's physics stamp.
class Fic1Hardware : public gz_ros2_control::GazeboSimSystemInterface {
 public:
  bool initSim(rclcpp::Node::SharedPtr& node, std::map<std::string, sim::Entity>& joints,
               const hardware_interface::HardwareInfo& info,
               sim::EntityComponentManager& ecm, unsigned int rate) override {
    loader_ = std::make_shared<pluginlib::ClassLoader<gz_ros2_control::GazeboSimSystemInterface>>(
        "gz_ros2_control", "gz_ros2_control::GazeboSimSystemInterface");
    wrapped_ = loader_->createSharedInstance("gz_ros2_control/GazeboSimSystem");
    ecm_ = &ecm;
    link_ = ecm.EntityByComponents(gz::sim::components::Name("fr3_link4"), gz::sim::components::Link());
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
    auto states = wrapped_->export_state_interfaces();
    states.emplace_back("fic1_clock", "time", &physics_time_);
    return states;
  }
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    return wrapped_->export_command_interfaces();
  }
  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string>& start, const std::vector<std::string>& stop) override {
    return wrapped_->perform_command_mode_switch(start, stop);
  }
  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& dt) override {
    physics_time_ = ecm_->Component<Fic1PhysicsTime>(link_)->Data();
    return wrapped_->read(time, dt);
  }
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& dt) override {
    return wrapped_->write(time, dt);
  }
 private:
  std::shared_ptr<pluginlib::ClassLoader<gz_ros2_control::GazeboSimSystemInterface>> loader_;
  std::shared_ptr<gz_ros2_control::GazeboSimSystemInterface> wrapped_;
  double physics_time_ = 0;
  sim::EntityComponentManager* ecm_ = nullptr;
  sim::Entity link_ = gz::sim::kNullEntity;
};
}  // namespace fr3_hmfc
PLUGINLIB_EXPORT_CLASS(fr3_hmfc::Fic1Hardware, gz_ros2_control::GazeboSimSystemInterface)
