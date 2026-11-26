#include "fr3_hmfc/fic1_contact.hpp"
#include "fr3_hmfc/controller_parameters.hpp"
#include "fr3_hmfc/franka_snapshot.hpp"
#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <atomic>
#include <fstream>
#include <iomanip>

namespace fr3_hmfc {
class Iac1e2RegulationController : public controller_interface::ControllerInterface {
  using Return = controller_interface::CallbackReturn;
  using Update = controller_interface::return_type;
  using V6 = Eigen::Matrix<double, 6, 1>;

 public:
  Return on_init() override {
    auto_declare<std::string>("output_dir", "");
    declare_parameters(*get_node(), {"held_joint"}, rclcpp::PARAMETER_INTEGER);
    declare_parameters(*get_node(), {"effort_limits_Nm"}, rclcpp::PARAMETER_DOUBLE_ARRAY);
    declare_parameters(*get_node(), {"preload_N", "desired_force_N", "force_gain",
        "adaptation_gain", "duration_s", "force_ramp_s", "nominal_angle_rad", "motion_kp", "motion_kv",
        "attitude_kp", "attitude_kv", "posture_kp", "posture_kv", "model_difference_step_s",
        "min_task_singular_value", "activation_speed_rad_s", "activation_tilt_rad",
        "max_sample_period_s", "max_measured_force_N", "contact_loss_N", "contact_loss_grace_s",
        "max_tool_tilt_rad", "max_normal_excursion_m", "max_effective_angle_deg", "max_force_command_N",
        "torque_rate_Nm_s"});
    return Return::SUCCESS;
  }

  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    std::vector<std::string> names;
    for (int i=1; i<=7; ++i) names.push_back("fr3_joint"+std::to_string(i)+"/effort");
    return {controller_interface::interface_configuration_type::INDIVIDUAL, names};
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    return {controller_interface::interface_configuration_type::INDIVIDUAL,
            {"fr3/robot_time", "fr3/robot_model", "fr3/robot_state"}};
  }

  Return on_configure(const rclcpp_lifecycle::State&) override {
    const auto node = get_node();
    output_ = node->get_parameter("output_dir").as_string();
    preload_ = node->get_parameter("preload_N").as_double();
    desired_ = node->get_parameter("desired_force_N").as_double();
    kf_ = node->get_parameter("force_gain").as_double();
    gamma_ = node->get_parameter("adaptation_gain").as_double();
    duration_ = node->get_parameter("duration_s").as_double();
    ramp_ = node->get_parameter("force_ramp_s").as_double();
    const auto held_joint = node->get_parameter("held_joint").as_int();
    if (held_joint < 1 || held_joint > 7) {
      RCLCPP_ERROR(node->get_logger(), "held_joint must be in [1, 7]");
      return Return::ERROR;
    }
    held_joint_ = static_cast<int>(held_joint - 1);
    if (output_.empty() || !(preload_ >= 0.5 && preload_ < desired_ && desired_ <= 10)
        || !std::isfinite(kf_) || kf_ <= 0 || !std::isfinite(gamma_) || gamma_ <= 0
        || !(ramp_ > 0 && duration_ >= ramp_+2 && duration_ <= 30))
      return Return::ERROR;
    try {
      motion_kp_ = positive(*node, "motion_kp");
      motion_kv_ = positive(*node, "motion_kv");
      attitude_kp_ = positive(*node, "attitude_kp");
      attitude_kv_ = positive(*node, "attitude_kv");
      posture_kp_ = positive(*node, "posture_kp");
      posture_kv_ = positive(*node, "posture_kv");
      difference_step_ = positive(*node, "model_difference_step_s");
      min_task_singular_value_ = positive(*node, "min_task_singular_value");
      activation_speed_ = positive(*node, "activation_speed_rad_s");
      activation_tilt_ = positive(*node, "activation_tilt_rad");
      max_sample_period_ = positive(*node, "max_sample_period_s");
      max_measured_force_ = positive(*node, "max_measured_force_N");
      contact_loss_ = positive(*node, "contact_loss_N");
      contact_loss_grace_ = positive(*node, "contact_loss_grace_s");
      max_tool_tilt_ = positive(*node, "max_tool_tilt_rad");
      max_normal_excursion_ = positive(*node, "max_normal_excursion_m");
      max_effective_angle_ = positive(*node, "max_effective_angle_deg");
      max_force_command_ = positive(*node, "max_force_command_N");
      torque_rate_ = positive(*node, "torque_rate_Nm_s");
      max_effective_angle_ *= std::acos(-1.0) / 180;
      nominal_angle_ = number(*node, "nominal_angle_rad");
      if (std::abs(nominal_angle_) > max_effective_angle_ || desired_ > max_force_command_)
        throw std::invalid_argument("Nominal angle or desired force exceeds configured limits");
      effort_ = joint_parameters(*node, "effort_limits_Nm", true);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(node->get_logger(), "%s", e.what());
      return Return::ERROR;
    }
    rows_.resize(static_cast<size_t>(2000*duration_)+2);
    log_.open(output_+"/regulation.csv");
    if (!log_) return Return::ERROR;
    log_ << std::setprecision(17)
         << "sim_time_s,time_s,fd_N,fm_N,uf_N,hat_rad,beta_rad,bar_rad,tilt_rad,"
            "x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,xd_m,yd_m,limited";
    for (const auto* prefix : {"q", "dq", "tau"})
      for (int i=1; i<=7; ++i) log_ << ',' << prefix << i;
    log_ << '\n';
    timer_ = node->create_wall_timer(std::chrono::milliseconds(50), [this] { drain(); });
    return Return::SUCCESS;
  }

  Return on_activate(const rclcpp_lifecycle::State&) override {
    try {
      snapshot_.bind(state_interfaces_);
      const auto state = snapshot_.sample();
      const auto pose = snapshot_.model->pose(franka::Frame::kEndEffector,state);
      const Eigen::Map<const Eigen::Matrix4d> transform(pose.data());
      reference_ = transform.topRightCorner<3,1>();
      rotation_ = transform.topLeftCorner<3,3>();
      hold_ = state.q[held_joint_];
      previous_tau_ = Eigen::Map<const V7>(state.tau_J_d.data());
      const double speed = Eigen::Map<const V7>(state.dq.data()).cwiseAbs().maxCoeff();
      if (speed > activation_speed_ || rotation_(2,2) > -std::cos(activation_tilt_))
        throw std::runtime_error("Regulation requires a stationary, vertical tool");
      estimator_ = Iac1Estimator(gamma_);
      first_ = true;
      start_ = previous_time_ = robot_time();
      return Return::SUCCESS;
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
      snapshot_.release_interfaces();
      return Return::ERROR;
    }
  }

  Update update(const rclcpp::Time&, const rclcpp::Duration&) override {
    try {
      const double now = robot_time(), t = now-start_, dt = now-previous_time_;
      if (!std::isfinite(now) || dt < 0 || dt > max_sample_period_ || (!first_ && dt == 0))
        throw std::runtime_error("Invalid physics time");
      const auto state = snapshot_.sample();
      const Eigen::Map<const V7> q(state.q.data()), dq(state.dq.data());
      const auto& model = *snapshot_.model;
      const auto pose = model.pose(franka::Frame::kEndEffector,state);
      const Eigen::Map<const Eigen::Matrix4d> transform(pose.data());
      const Eigen::Vector3d p = transform.topRightCorner<3,1>();
      const Eigen::Matrix3d rotation = transform.topLeftCorner<3,3>();
      const double tilt = std::acos(std::clamp(-rotation(2,2), -1.0, 1.0));
      const double fm = state.O_F_ext_hat_K[2];
      if (!q.allFinite() || !dq.allFinite() || !std::isfinite(fm) || std::abs(fm)>max_measured_force_ ||
          (t>contact_loss_grace_ && fm<contact_loss_) || tilt>max_tool_tilt_ || std::abs(p.z()-reference_.z())>max_normal_excursion_)
        throw std::runtime_error("Regulation force, pose or state outside operating limits");
      const auto jacobian = model.zeroJacobian(franka::Frame::kEndEffector,state);
      const Eigen::Map<const J67> j(jacobian.data());
      const V6 velocity = j*dq;

      // Directional derivative of the geometric Jacobian at the measured configuration.
      auto before = state, after = state;
      const double step = difference_step_;
      Eigen::Map<V7>(before.q.data()) = q-step*dq;
      Eigen::Map<V7>(after.q.data()) = q+step*dq;
      const auto jm = model.zeroJacobian(franka::Frame::kEndEffector,before);
      const auto jp = model.zeroJacobian(franka::Frame::kEndEffector,after);
      V7 bias = V7::Zero();
      bias.head<6>() = (Eigen::Map<const J67>(jp.data())-Eigen::Map<const J67>(jm.data()))*dq/(2*step);

      M7 a;
      a.topRows<6>() = j;
      a.row(6) = V7::Unit(held_joint_).transpose();
      const Eigen::JacobiSVD<M7> svd(a);
      if (svd.singularValues().minCoeff()<min_task_singular_value_)
        throw std::runtime_error("Stationary task mapping near singularity");
      const auto mapping = a.partialPivLu();
      V7 u = V7::Zero();
      u.head<2>() = motion_kp_*(reference_-p).head<2>()-motion_kv_*velocity.head<2>();
      Eigen::Vector3d rotation_error = Eigen::Vector3d::Zero();
      for (int i=0; i<3; ++i) rotation_error += 0.5*rotation.col(i).cross(rotation_.col(i));
      u.segment<3>(3) = attitude_kp_*rotation_error-attitude_kv_*velocity.tail<3>();
      u[6] = posture_kp_*(hold_-q[held_joint_])-posture_kv_*dq[held_joint_];

      const auto m = model.mass(state);
      const auto c = model.coriolis(state);
      const Eigen::Map<const M7> mass(m.data());
      const Eigen::Map<const V7> coriolis(c.data());
      const V7 tangent = mapping.solve(V7::Unit(0));
      estimator_.sample(mass*tangent,dq,first_ ? 0 : dt,nominal_angle_);
      const double theta = estimator_.bar_theta;
      if (!std::isfinite(theta) || std::abs(theta)>max_effective_angle_)
        throw std::runtime_error("Effective angle outside the exp020 limit");
      const double fd = preload_ + (desired_-preload_)*smooth(t/ramp_);
      const double uf = std::clamp(fd+kf_*(fd-fm),0.0,max_force_command_);
      const V7 raw = coriolis + mass*mapping.solve(u-bias)
          + uf*(std::sin(theta)*j.row(0).transpose()-std::cos(theta)*j.row(2).transpose());
      if (!raw.allFinite()) throw std::runtime_error("Nonfinite regulation torque");
      V7 tau;
      bool limited = false;
      for (int i=0; i<7; ++i) {
        const double bound = effort_[i];
        tau[i] = std::clamp(std::clamp(raw[i],-bound,bound),
                            previous_tau_[i]-torque_rate_*dt,previous_tau_[i]+torque_rate_*dt);
        limited |= std::abs(tau[i]-raw[i])>1e-9;
        if (!command_interfaces_[i].set_value(tau[i])) throw std::runtime_error("Effort write failed");
      }
      estimator_.set_drift(tangent.dot(tau-coriolis),fm);
      previous_time_=now;
      previous_tau_=tau;
      first_=false;
      const auto index = count_.load(std::memory_order_relaxed);
      if (!done_ && index < rows_.size()) {
        rows_[index] = {now,t,fd,fm,uf,estimator_.hat_theta,estimator_.beta,theta,tilt,
                        p.x(),p.y(),p.z(),velocity[0],velocity[1],velocity[2],
                        reference_.x(),reference_.y(),double(limited),
                        q[0],q[1],q[2],q[3],q[4],q[5],q[6],
                        dq[0],dq[1],dq[2],dq[3],dq[4],dq[5],dq[6],
                        tau[0],tau[1],tau[2],tau[3],tau[4],tau[5],tau[6]};
        count_.store(index+1,std::memory_order_release);
        if (t>=duration_) done_=true;
      }
      return Update::OK;
    } catch (const std::exception& e) {
      zero_effort();
      RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
      return Update::ERROR;
    }
  }

  Return on_deactivate(const rclcpp_lifecycle::State&) override {
    zero_effort();
    snapshot_.release_interfaces();
    return Return::SUCCESS;
  }

 private:
  double robot_time() const { return state_interfaces_.front().get_optional().value(); }

  void zero_effort() {
    for (auto& command : command_interfaces_) (void)command.set_value(0.0);
  }

  void drain() {
    const bool finished = done_.load(std::memory_order_acquire);
    const auto count = count_.load(std::memory_order_acquire);
    while (written_<count) {
      const auto& row = rows_[written_++];
      for (size_t i=0;i<row.size();++i) log_ << (i?",":"") << row[i];
      log_ << '\n';
    }
    log_.flush();
    if (finished && log_ && !marker_) {
      std::ofstream(output_+"/regulation_complete.txt") << "Regulation recorded\n";
      marker_ = true;
    }
  }

  FrankaSnapshot snapshot_;
  Iac1Estimator estimator_;
  std::string output_;
  int held_joint_ = 0;
  double preload_=0, desired_=0, kf_=0, gamma_=0, duration_=0, ramp_=0;
  double motion_kp_=0, motion_kv_=0, attitude_kp_=0, attitude_kv_=0, posture_kp_=0, posture_kv_=0;
  double difference_step_=0, min_task_singular_value_=0, activation_speed_=0, activation_tilt_=0;
  double max_sample_period_=0, max_measured_force_=0, contact_loss_=0, contact_loss_grace_=0;
  double max_tool_tilt_=0, max_normal_excursion_=0, max_effective_angle_=0, nominal_angle_=0;
  double max_force_command_=0, torque_rate_=0;
  std::vector<double> effort_;
  double start_=0, previous_time_=0, hold_=0;
  bool first_=true, marker_=false;
  Eigen::Vector3d reference_;
  Eigen::Matrix3d rotation_;
  V7 previous_tau_;
  std::vector<std::array<double,39>> rows_;
  std::atomic<size_t> count_{0};
  std::atomic<bool> done_{false};
  size_t written_=0;
  std::ofstream log_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace fr3_hmfc
PLUGINLIB_EXPORT_CLASS(fr3_hmfc::Iac1e2RegulationController, controller_interface::ControllerInterface)
