#include <gz_ros2_control/gz_system_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Link.hh>
#include "fr3_hmfc/fic1_physics_time.hpp"
#include "fr3_hmfc/analytic_contact_force.hpp"
#include "fr3_hmfc/fic1_contact.hpp"
#include "fr3_hmfc/sphere_tool.hpp"
#include <franka/robot_state.h>
#include <franka_hardware/model.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <fstream>
#include <vector>

namespace fr3_hmfc {
// The pinned controller_manager passes asynchronous /clock time into update().
// ResourceManager also substitutes /clock in read(); use the contact system's physics stamp.
class HfsHardware : public gz_ros2_control::GazeboSimSystemInterface {
 public:
  bool initSim(rclcpp::Node::SharedPtr& node, std::map<std::string, sim::Entity>& joints,
               const hardware_interface::HardwareInfo& info,
               sim::EntityComponentManager& ecm, unsigned int rate) override {
    loader_ = std::make_shared<pluginlib::ClassLoader<gz_ros2_control::GazeboSimSystemInterface>>(
        "gz_ros2_control", "gz_ros2_control::GazeboSimSystemInterface");
    wrapped_ = loader_->createSharedInstance("franka_gazebo_hardware/FrankaGazeboHardwareInterface");
    initial_force_=std::stod(info.hardware_parameters.at("initial_normal_force"));
    if (!std::isfinite(initial_force_) || initial_force_<0 || initial_force_>10) return false;
    const auto seed=info.hardware_parameters.find("seed_force_from_preload");
    seed_force_from_preload_=seed!=info.hardware_parameters.end() && seed->second=="true";
    const auto& p=info.hardware_parameters;
    tool_={std::stod(p.at("tool_tcp_z")),std::stod(p.at("tool_mass")),
           std::stod(p.at("tool_com_z")),std::stod(p.at("tool_ixx")),std::stod(p.at("tool_izz"))};
    if (!std::isfinite(tool_.mass) || tool_.mass<=0) return false;
    if (p.count("tool_iyy")) tool_.iyy=std::stod(p.at("tool_iyy"));
    if (p.count("tool_com_x")) tool_.com_x=std::stod(p.at("tool_com_x"));
    if (p.count("tool_com_y")) tool_.com_y=std::stod(p.at("tool_com_y"));
    if (p.count("tool_ixy")) tool_.ixy=std::stod(p.at("tool_ixy"));
    if (p.count("tool_ixz")) tool_.ixz=std::stod(p.at("tool_ixz"));
    if (p.count("tool_iyz")) tool_.iyz=std::stod(p.at("tool_iyz"));
    if (const auto path = p.find("force_error_profile"); path != p.end()) {
      std::ifstream input(path->second);
      double time, error;
      bool valid = input.is_open();
      while (valid && (input >> std::ws) && !input.eof()) {
        if (!(input >> time >> error) || !std::isfinite(time) || !std::isfinite(error) ||
            (force_error_.empty() ? time != 0.0 : time <= force_error_.back()[0])) {
          valid = false;
          break;
        }
        force_error_.push_back({time, error});
      }
      if (!valid || !input.eof() || force_error_.empty()) {
        RCLCPP_ERROR(node->get_logger(), "Invalid HFS force error profile: %s", path->second.c_str());
        return false;
      }
    }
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
      } else if (state.get_name() == "fr3/robot_model") {
        const double pointer=state.get_optional().value();
        std::memcpy(&model_, &pointer, sizeof(model_));
        states.push_back(std::move(state));
      } else if (state.get_prefix_name() == "fr3_tcp") {
        for (size_t i=0;i<names.size();++i)
          if (state.get_interface_name() == names[i]) states.emplace_back("fr3_tcp", names[i], &tcp_[i]);
      } else {
        for (int i=1;i<=7;++i)
          if (state.get_name()=="fr3_joint"+std::to_string(i)+"/effort") measured_effort_.emplace_back(state);
        states.push_back(std::move(state));
      }
    }
    states.emplace_back("fr3", "robot_time", &physics_time_);
    states.emplace_back("fr3", "analytic_normal_force", &analytic_normal_force_);
    states.emplace_back("fr3", "analytic_tangential_force", &analytic_tangential_force_);
    return states;
  }
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    auto commands=wrapped_->export_command_interfaces();
    // Legacy handles share the wrapped command storage.
    for (int i=1;i<=7;++i) for (const auto& command:commands)
      if (command.get_name()=="fr3_joint"+std::to_string(i)+"/effort") effort_handles_.emplace_back(command);
    return commands;
  }
  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string>& start, const std::vector<std::string>& stop) override {
    const auto result=wrapped_->perform_command_mode_switch(start, stop);
    if (result==hardware_interface::return_type::OK) {
      if (std::find(stop.begin(),stop.end(),"fr3_joint1/effort")!=stop.end()) effort_active_=false;
      if (std::find(start.begin(),start.end(),"fr3_joint1/effort")!=start.end()) {
        effort_active_=true;
        effort_start_time_=physics_time_;
      }
    }
    return result;
  }
  hardware_interface::return_type read(const rclcpp::Time&, const rclcpp::Duration& dt) override {
    physics_time_ = ecm_->Component<Fic1PhysicsTime>(link_)->Data();
    if (const auto* force=ecm_->Component<AnalyticNormalForce>(link_)) {
      analytic_normal_force_=force->Data();
    }
    if (const auto* force=ecm_->Component<AnalyticTangentialForce>(link_)) {
      analytic_tangential_force_=force->Data();
    }
    const auto result=wrapped_->read(rclcpp::Time(static_cast<int64_t>(std::llround(physics_time_*1e9)), RCL_ROS_TIME), dt);
    if (result != hardware_interface::return_type::OK || (!wrapped_box_ || !model_)) return hardware_interface::return_type::ERROR;
    auto state=wrapped_box_->get();
    update_tool_state(state);
    // The residual estimates environment-on-robot wrench. Match Franka's TCP
    // interfaces, which report robot-on-environment wrench in stiffness axes.
    for (size_t i=0;i<6;++i) tcp_[i]=-state.K_F_ext_hat_K[i];
    if (!force_error_.empty()) {
      const double t = effort_active_ ? physics_time_ - effort_start_time_ : 0.0;
      const auto next = std::upper_bound(force_error_.begin(), force_error_.end(), t,
          [](double time, const auto& point) { return time < point[0]; });
      double error = force_error_.front()[1];
      if (next == force_error_.end()) {
        error = force_error_.back()[1];
      } else if (next != force_error_.begin()) {
        const auto& previous = *(next - 1);
        const double fraction = (t - previous[0]) / ((*next)[0] - previous[0]);
        error = (1.0 - fraction) * previous[1] + fraction * (*next)[1];
      }
      // Project base +Z into stiffness axes and apply the robot-on-environment sign.
      for (size_t i = 0; i < 3; ++i) tcp_[i] -= state.O_T_EE[2 + 4*i] * error;
    }
    if (!effort_active_) {
      // Equivalent torque of the pre-contact position hold, excluding backend gravity.
      const auto c=model_->coriolis(state);
      const auto j=model_->zeroJacobian(franka::Frame::kEndEffector,state);
      for (size_t i=0;i<7;++i) last_command_[i]=c[i]-j[2+6*i]*initial_force_;
    }
    state.tau_J_d=last_command_;
    state.time=franka::Duration(static_cast<uint64_t>(std::llround(physics_time_*1000)));
    box_.set(state);
    return result;
  }
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& dt) override {
    if (effort_active_) {
      if (effort_handles_.size()!=7) return hardware_interface::return_type::ERROR;
      for (size_t i=0;i<7;++i) last_command_[i]=effort_handles_[i].get_optional().value();
    }
    return wrapped_->write(time, dt);
  }
 private:
  void update_tool_state(franka::RobotState& state) {
    tool_.apply(state);
    if (measured_effort_.size()!=7) throw std::runtime_error("Missing loaded-tool effort states");
    const auto ma=model_->mass(state);
    const auto ca=model_->coriolis(state), ga=model_->gravity(state);
    const auto ja=model_->zeroJacobian(franka::Frame::kEndEffector,state);
    const J67 j=Eigen::Map<const J67>(ja.data());
    const V7 dq=Eigen::Map<const V7>(state.dq.data());
    const double dt=physics_time_-last_read_time_;
    V7 ddq=V7::Zero();
    if (have_velocity_ && dt>0) ddq=(dq-previous_dq_)/dt;
    // Start from the known simulated preload so spawn timing does not set the initial force error.
    if (!have_velocity_ && seed_force_from_preload_) filtered_external_=j.row(2).transpose()*initial_force_;
    previous_dq_=dq; last_read_time_=physics_time_; have_velocity_=true;
    V7 measured;
    for (int i=0;i<7;++i) measured[i]=measured_effort_[i].get_optional().value();
    const V7 residual=Eigen::Map<const M7>(ma.data())*ddq+
        Eigen::Map<const V7>(ca.data())+Eigen::Map<const V7>(ga.data())-measured;
    // Same 5 Hz torque filter as the pinned official backend, using the loaded model.
    const double alpha=dt>0?dt/(dt+1/(2*M_PI*5)):0;
    filtered_external_+=alpha*(residual-filtered_external_);
    const Eigen::Matrix<double,6,1> wrench=j.transpose().completeOrthogonalDecomposition().solve(filtered_external_);
    state.O_T_EE=model_->pose(franka::Frame::kEndEffector,state);
    state.O_T_EE_d=state.O_T_EE_c=state.O_T_EE;
    const Eigen::Matrix3d rotation=Eigen::Map<const Eigen::Matrix4d>(state.O_T_EE.data()).topLeftCorner<3,3>();
    Eigen::Map<Eigen::Matrix<double,6,1>>(state.O_F_ext_hat_K.data())=wrench;
    Eigen::Map<Eigen::Vector3d>(state.K_F_ext_hat_K.data())=rotation.transpose()*wrench.head<3>();
    Eigen::Map<Eigen::Vector3d>(state.K_F_ext_hat_K.data()+3)=rotation.transpose()*wrench.tail<3>();
    Eigen::Map<V7>(state.tau_ext_hat_filtered.data())=filtered_external_;
    Eigen::Map<V7>(state.tau_J.data())=measured;
    Eigen::Map<Eigen::Matrix<double,6,1>>(state.O_dP_EE_d.data())=j*dq;
    state.O_dP_EE_c=state.O_dP_EE_d;
  }
  std::shared_ptr<pluginlib::ClassLoader<gz_ros2_control::GazeboSimSystemInterface>> loader_;
  std::shared_ptr<gz_ros2_control::GazeboSimSystemInterface> wrapped_;
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState>* wrapped_box_ = nullptr;
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState> box_;
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState>* box_ptr_ = &box_;
  std::array<double,6> tcp_{};
  franka_hardware::Model* model_=nullptr;
  std::vector<hardware_interface::Handle> effort_handles_;
  std::vector<hardware_interface::Handle> measured_effort_;
  SphereTool tool_;
  V7 previous_dq_=V7::Zero(),filtered_external_=V7::Zero();
  double last_read_time_=0;
  bool have_velocity_=false,seed_force_from_preload_=false;
  std::array<double,7> last_command_{};
  double initial_force_=0;
  double analytic_normal_force_=0;
  double analytic_tangential_force_=0;
  bool effort_active_=false;
  std::vector<std::array<double, 2>> force_error_;
  double effort_start_time_=0;
  double physics_time_ = 0;
  sim::EntityComponentManager* ecm_ = nullptr;
  sim::Entity link_ = gz::sim::kNullEntity;
};
}  // namespace fr3_hmfc
PLUGINLIB_EXPORT_CLASS(fr3_hmfc::HfsHardware, gz_ros2_control::GazeboSimSystemInterface)
