#include "fr3_hmfc/fic1_model.hpp"
#include <iomanip>
#include <memory>
#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace fr3_hmfc {
class Fic1Controller : public controller_interface::ControllerInterface {
 public:
  controller_interface::CallbackReturn on_init() override {
    auto_declare<std::string>("model_urdf", "");
    auto_declare<std::string>("output_dir", "");
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    return {controller_interface::interface_configuration_type::INDIVIDUAL,
            {"fr3_joint2/effort", "fr3_joint4/effort"}};
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    return {controller_interface::interface_configuration_type::INDIVIDUAL,
            {"fr3_joint2/position", "fr3_joint2/velocity", "fr3_joint2/effort",
             "fr3_joint4/position", "fr3_joint4/velocity", "fr3_joint4/effort", "fic1_clock/time"}};
  }
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&) override {
    try {
      model_ = std::make_unique<Fic1Model>(get_node()->get_parameter("model_urdf").as_string());
      output_dir_ = get_node()->get_parameter("output_dir").as_string();
      log_.open(output_dir_ + "/fic1_controller.csv");
      if (!log_) throw std::runtime_error("Cannot open controller CSV");
      log_ << std::setprecision(17)
           << "sim_time_s,time_s,period_s,px_m,pz_m,vx_mps,vz_mps,pdx_m,pdz_m,vdx_mps,vdz_mps,"
           << "q2_rad,q4_rad,dq2_radps,dq4_radps,tau2_Nm,tau4_Nm,effort2_Nm,effort4_Nm,"
           << "upx_mps2,upz_mps2,Fx_N,Fz_N\n";
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
      return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    started_ = false; finished_ = false;
    // Seed the torque before the first active physics step.
    return update(rclcpp::Time(0), rclcpp::Duration(0, 0)) == controller_interface::return_type::OK
        ? controller_interface::CallbackReturn::SUCCESS : controller_interface::CallbackReturn::ERROR;
  }
  controller_interface::return_type update(const rclcpp::Time&,
                                          const rclcpp::Duration&) override {
    try {
      const double physics_time = state_interfaces_[6].get_optional().value();
      if (!started_) { start_ = physics_time; previous_ = physics_time; started_ = true; }
      const double t = physics_time - start_;
      const double dt = physics_time - previous_;
      previous_ = physics_time;
      const V2 q(state_interfaces_[0].get_optional().value(), state_interfaces_[3].get_optional().value());
      const V2 dq(state_interfaces_[1].get_optional().value(), state_interfaces_[4].get_optional().value());
      const auto out = model_->evaluate(q, dq, t);
      for (int i = 0; i < 2; ++i)
        if (!command_interfaces_[i].set_value(out.tau[i]))
          throw std::runtime_error("FIC1 effort command failed");
      if (!finished_) {
        log_ << physics_time << ',' << t << ',' << dt;
        for (const auto& v : {out.p, out.v, out.pd, out.vd, q, dq, out.tau,
             V2(state_interfaces_[2].get_optional().value(), state_interfaces_[5].get_optional().value()),
             out.up, out.force}) log_ << ',' << v[0] << ',' << v[1];
        log_ << '\n';
        if (++rows_ % 100 == 0) log_.flush();
        if (t >= 36) {
          log_.flush();
          std::ofstream(output_dir_ + "/fic1_complete.txt") << "36 s completed\n";
          finished_ = true;
        }
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
      return controller_interface::return_type::ERROR;
    }
    return controller_interface::return_type::OK;
  }
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    log_.flush();
    return controller_interface::CallbackReturn::SUCCESS;
  }
 private:
  std::unique_ptr<Fic1Model> model_;
  std::ofstream log_;
  std::string output_dir_;
  double start_ = 0;
  double previous_ = 0;
  bool started_ = false, finished_ = false;
  unsigned rows_ = 0;
};
}  // namespace fr3_hmfc
PLUGINLIB_EXPORT_CLASS(fr3_hmfc::Fic1Controller, controller_interface::ControllerInterface)
