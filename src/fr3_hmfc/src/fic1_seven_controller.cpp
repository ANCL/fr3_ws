#include "fr3_hmfc/fic1_seven.hpp"
#include "fr3_hmfc/ac1e2_estimator.hpp"
#include "fr3_hmfc/franka_snapshot.hpp"
#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <fstream>
#include <iomanip>
#include <chrono>

namespace fr3_hmfc {
constexpr double calibration_perturbation_s = 2;
class Fic1SevenController : public controller_interface::ControllerInterface {
 public:
  controller_interface::CallbackReturn on_init() override {
    auto_declare<std::string>("output_dir", "");
    auto_declare<double>("desired_force", 10);
    auto_declare<double>("initial_normal_force", 0);
    auto_declare<double>("normal_position", 0.2);
    auto_declare<bool>("iac1", false);
    auto_declare<double>("force_gain", 0);
    auto_declare<double>("ac1e2_gain", 0);
    auto_declare<double>("initial_angle_deg", -20);
    auto_declare<bool>("stationary_reference", false);
    auto_declare<bool>("fic2a3", false);
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    std::vector<std::string> names;
    for (int i=1; i<=7; ++i) names.push_back("fr3_joint"+std::to_string(i)+"/effort");
    return {controller_interface::interface_configuration_type::INDIVIDUAL, names};
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    std::vector<std::string> names;
    for (int i=1; i<=7; ++i) for (const auto& s : {"position", "velocity", "effort"})
      names.push_back("fr3_joint"+std::to_string(i)+"/"+s);
    names.insert(names.end(), {"fr3/robot_time", "fr3/robot_model", "fr3/robot_state"});
    return {controller_interface::interface_configuration_type::INDIVIDUAL, names};
  }
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&) override {
    output_ = get_node()->get_parameter("output_dir").as_string();
    fd_ = get_node()->get_parameter("desired_force").as_double();
    initial_force_=get_node()->get_parameter("initial_normal_force").as_double();
    normal_position_=get_node()->get_parameter("normal_position").as_double();
    iac1_=get_node()->get_parameter("iac1").as_bool();
    kf_=get_node()->get_parameter("force_gain").as_double();
    ac_gain_=get_node()->get_parameter("ac1e2_gain").as_double();
    const double initial_deg=get_node()->get_parameter("initial_angle_deg").as_double();
    initial_angle_=initial_deg*std::acos(-1.0)/180.0;
    stationary_reference_=get_node()->get_parameter("stationary_reference").as_bool();
    fic2a3_=get_node()->get_parameter("fic2a3").as_bool();
    if (!std::isfinite(ac_gain_) || ac_gain_<0 || !std::isfinite(initial_deg) ||
        std::abs(initial_deg)>ac1e2_sector_deg ||
        (ac_gain_>0 && (iac1_ || kf_<=0)) || (fic2a3_ && (iac1_ || kf_>0)) ||
        !std::isfinite(kf_) || kf_<0 || (kf_>0 && fd_<=0))
      return controller_interface::CallbackReturn::ERROR;
    prefix_=fic2a3_ ? "fic2a3" : ac_gain_>0 ? "ac1e2" :
        iac1_ ? (kf_>0 ? "iac1e2" : "iac1") : "fic1";
    if (!std::isfinite(normal_position_)) return controller_interface::CallbackReturn::ERROR;
    if (!std::isfinite(initial_force_) || initial_force_<0 || initial_force_>10) return controller_interface::CallbackReturn::ERROR;
    if (!std::isfinite(fd_) || fd_<0 || fd_>10) return controller_interface::CallbackReturn::ERROR;
    // Bounded preallocation; disk I/O is performed by the executor timer only.
    rows_.resize(40010); written_=0; count_.store(0); done_.store(false); marker_=false;
    if (!output_.empty()) {
      log_.open(output_+"/"+prefix_+"_controller.csv");
      if (!log_) return controller_interface::CallbackReturn::ERROR;
      log_ << std::setprecision(17) << "sim_time_s,time_s,period_s,px_m,pz_m,vx_mps,vz_mps,pdx_m,pdz_m,vdx_mps,vdz_mps";
      for (const auto& s : {"q", "dq", "tau", "raw", "total", "effort"})
        for(int i=1;i<=7;++i) log_ << ',' << s << i;
      log_ << ",upx,upz,sigma,model_q_error,model_time_error_s,wrench_x,wrench_y,wrench_z,compute_us,limited,force_command_N,command_state_error_Nm";
      if (iac1_) log_ << ",hat_theta_rad,beta_rad,bar_theta_rad,force_measured_N,force_x_command_N,force_z_command_N";
      if (fic2a3_) log_ << ",psi_rad,psi_d_rad,dpsi_radps,dpsi_d_radps,upsi_radps2";
      if (kf_>0 && !iac1_) log_ << ",force_measured_N,force_x_command_N,force_z_command_N";
      if (kf_>0) log_ << ",force_unblended_N,startup_blend,tangent_inertia_kg";
      if (ac_gain_>0) log_ << ",hat_theta_rad,hat_rate_radps";
      log_ << '\n';
      timer_ = get_node()->create_wall_timer(std::chrono::milliseconds(50), [this] { drain(); });
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    try {
      snapshot_.bind(state_interfaces_);
      const auto state = snapshot_.sample();
      hold_ = Eigen::Map<const V7>(state.q.data());
      if (Eigen::Map<const V7>(state.dq.data()).cwiseAbs().maxCoeff()>0.05)
        throw std::runtime_error("Activation requires a stationary robot");
      previous_tau_ = Eigen::Map<const V7>(state.tau_J_d.data());
      const auto initial = seven_control(*snapshot_.model,state,hold_,0,fd_,initial_force_,
                                         normal_position_,nullptr,0,fic2a3_);
      initial_residual_ = previous_tau_ - initial.raw;
      if (kf_>0) {
        // Constrain normal acceleration while all seven joints remain active.
        const Eigen::Matrix<double,2,7> jacobian = initial.a.topRows<2>();
        const Eigen::Matrix2d mobility = jacobian * initial.mass.ldlt().solve(jacobian.transpose());
        initial_tangent_inertia_ = 1/(mobility(0,0) - mobility(0,1)*mobility(1,0)/mobility(1,1));
      }
      first_cycle_=true;
      ac_angle_=stationary_reference_ ? 0 : initial_angle_;
      ac_rate_=0;
      start_ = previous_time_ = state_interfaces_[21].get_optional().value();

      return update(rclcpp::Time(0),rclcpp::Duration(0,0))==controller_interface::return_type::OK ?
          controller_interface::CallbackReturn::SUCCESS : controller_interface::CallbackReturn::ERROR;
    } catch (const std::exception& e) { return fail_activate(e.what()); }
  }
  controller_interface::return_type update(const rclcpp::Time&, const rclcpp::Duration&) override {
    try {
      const auto wall = std::chrono::steady_clock::now();
      const double now=state_interfaces_[21].get_optional().value(), t=now-start_, dt=now-previous_time_;
      if (!std::isfinite(now) || dt<0 || dt>0.0021 || (dt==0 && !first_cycle_))
        throw std::runtime_error("Invalid, repeated or stalled robot time");
      const auto state=snapshot_.sample();
      double mismatch=0;
      for (int i=0;i<7;++i) {
        mismatch=std::max({mismatch, std::abs(state.q[i]-state_interfaces_[3*i].get_optional().value()),
            std::abs(state.dq[i]-state_interfaces_[3*i+1].get_optional().value())});
        if (state.q[i]<=lower_[i] || state.q[i]>=upper_[i] || std::abs(state.dq[i])>speed_[i])
          throw std::runtime_error("Joint position or speed limit");
      }
      const double age=now-state.time.toSec();
      if (mismatch>1e-9 || age< -1e-6 || age>0.0011) throw std::runtime_error("Stale Franka model/state snapshot");
      const double command_state_error=(Eigen::Map<const V7>(state.tau_J_d.data())-previous_tau_).cwiseAbs().maxCoeff();
      double measured_force=0;
      if (iac1_ || kf_>0) {
        measured_force=kf_>0 ? state.O_F_ext_hat_K[2] :
            Eigen::Map<const Eigen::Vector3d>(state.O_F_ext_hat_K.data()).norm();
        if (!std::isfinite(measured_force)) throw std::runtime_error("Nonfinite normal force");
      }
      const bool calibration_wait=stationary_reference_ && t<calibration_perturbation_s;
      const bool calibration_start=stationary_reference_ && !calibration_wait &&
          previous_time_-start_<calibration_perturbation_s;
      if (ac_gain_>0 && calibration_start)
        ac_angle_=initial_angle_;
      else if (ac_gain_>0)
        ac_angle_=std::clamp(ac_angle_+dt*ac_rate_,-ac1e2_sector,ac1e2_sector);
      const double correction=kf_*(fd_-measured_force);
      const double uf=fd_+correction;
      const auto o=seven_control(*snapshot_.model,state,hold_,t,fd_,initial_force_,normal_position_,
                                  iac1_ ? &estimator_ : nullptr,
                                  calibration_wait || calibration_start ? 0 : dt,fic2a3_,correction,
                                  calibration_wait ? 0 : initial_angle_,ac_gain_>0 ? ac_angle_ : 0,
                                  stationary_reference_);
      if (ac_gain_>0 && !calibration_wait)
        ac_rate_=ac1e2_rate(ac_angle_,ac_gain_,uf/fd_,
            o.pd-Eigen::Vector2d(o.p.x(),o.p.z()),o.vd-Eigen::Vector2d(o.v.x(),o.v.z()));
      if (t>1 && o.p.z()>normal_position_+0.002 && fd_>0) throw std::runtime_error("Contact lost");
      const V7 raw=o.raw+(1-smooth(t))*initial_residual_;
      V7 tau=raw; bool limited=false;
      for (int i=0;i<7;++i) {
        tau[i]=std::clamp(raw[i],-effort_[i],effort_[i]);
        const double change=1000*dt;
        tau[i]=std::clamp(tau[i],previous_tau_[i]-change,previous_tau_[i]+change);
        limited |= std::abs(tau[i]-raw[i])>1e-10;
      }
      if (iac1_) {
        const double drift=o.tangent_basis.dot(tau-o.coriolis);
        if (!std::isfinite(drift)) throw std::runtime_error("Nonfinite IAC momentum drift");
        estimator_.set_drift(drift, measured_force);
      }
      for (int i=0;i<7;++i) if (!command_interfaces_[i].set_value(tau[i]))
        throw std::runtime_error("Effort write failed");
      previous_time_=now; previous_tau_=tau; first_cycle_=false;
      const auto index=count_.load(std::memory_order_relaxed);
      if (!done_.load() && index<rows_.size()) {
        auto& row=rows_[index]; size_t k=0;
        for (double value : {now,t,dt,o.p.x(),o.p.z(),o.v.x(),o.v.z(),o.pd.x(),o.pd.y(),o.vd.x(),o.vd.y()}) row[k++]=value;
        for (int group=0;group<6;++group) for(int i=0;i<7;++i)
          row[k++]=group==0?state.q[i]:group==1?state.dq[i]:group==2?tau[i]:group==3?raw[i]:
                   group==4?tau[i]+o.gravity[i]:state_interfaces_[3*i+2].get_optional().value();
        for(double value : {o.u[0],o.u[1],o.sigma,mismatch,age,state.O_F_ext_hat_K[0],state.O_F_ext_hat_K[1],state.O_F_ext_hat_K[2],
            std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-wall).count(),double(limited),o.force_command,command_state_error}) row[k++]=value;
        if (iac1_) {
          for (double value : {estimator_.hat_theta, estimator_.beta, estimator_.bar_theta,
                               measured_force,o.force_input.x(),o.force_input.y()})
            row[k++]=value;
        }
        if (fic2a3_) {
          for (double value : {o.pitch, fic2a3_pitch_reference, o.pitch_velocity, 0.0, o.u[fic2a3_pitch_row]})
            row[k++]=value;
        }
        if (kf_>0 && !iac1_)
          for (double value : {measured_force,o.force_input.x(),o.force_input.y()}) row[k++]=value;
        if (kf_>0)
          for (double value : {uf,smooth(t),initial_tangent_inertia_}) row[k++]=value;
        if (ac_gain_>0)
          for (double value : {ac_angle_,ac_rate_}) row[k++]=value;
        count_.store(index+1,std::memory_order_release);
        if(t>=36) done_.store(true);
      }
      return controller_interface::return_type::OK;
    } catch (const std::exception& e) {
      // Controller manager deactivates an ERROR controller; backend supplies gravity during release.
      for(auto& command:command_interfaces_) (void)command.set_value(0.0);
      RCLCPP_ERROR(get_node()->get_logger(),"%s: %s",prefix_.c_str(),e.what());
      return controller_interface::return_type::ERROR;
    }
  }
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    snapshot_.release_interfaces();
    for(auto& command:command_interfaces_) (void)command.set_value(0.0);
    return controller_interface::CallbackReturn::SUCCESS;
  }
 private:
  controller_interface::CallbackReturn fail_activate(const char* message) {
    RCLCPP_ERROR(get_node()->get_logger(),"%s",message);
    return controller_interface::CallbackReturn::ERROR;
  }
  void drain() {
    const auto count=count_.load(std::memory_order_acquire);
    while(written_<count) {
      const auto& row=rows_[written_++];
      const size_t columns=65 + (iac1_ ? 6 : fic2a3_ ? 5 : 0) +
          (kf_>0 ? (iac1_ ? 3 : 6) : 0) + (ac_gain_>0 ? 2 : 0);
      for(size_t i=0;i<columns;++i) log_ << (i?",":"") << row[i];
      log_ << '\n';
    }
    log_.flush();
    if(done_.load(std::memory_order_acquire) && written_==count_.load(std::memory_order_acquire) && !marker_) { std::ofstream(output_+"/"+prefix_+"_complete.txt") << "36 s completed\n"; marker_=true; }
  }
  FrankaSnapshot snapshot_;
  Iac1Estimator estimator_;
  V7 hold_,initial_residual_,previous_tau_;
  std::vector<std::array<double,74>> rows_;
  std::atomic<size_t> count_{0}; std::atomic<bool> done_{false};
  size_t written_=0; bool marker_=false, first_cycle_=true;
  std::ofstream log_; std::string output_,prefix_; rclcpp::TimerBase::SharedPtr timer_;
  bool iac1_=false, fic2a3_=false, stationary_reference_=false;
  double ac_gain_=0,ac_angle_=0,ac_rate_=0,initial_angle_=Iac1Estimator::initial_angle;
  double initial_tangent_inertia_=0;
  double start_=0,previous_time_=0,fd_=10,initial_force_=0,normal_position_=0.2,kf_=0;
  const std::array<double,7> effort_{87,87,87,87,12,12,12}, speed_{2.62,2.62,2.62,2.62,5.26,4.18,5.26};
  const std::array<double,7> lower_{-2.9007,-1.8361,-2.9007,-3.077,-2.8763,0.4398,-3.0508};
  const std::array<double,7> upper_{2.9007,1.8361,2.9007,-0.1169,2.8763,4.6216,3.0508};
};
}  // namespace fr3_hmfc
PLUGINLIB_EXPORT_CLASS(fr3_hmfc::Fic1SevenController, controller_interface::ControllerInterface)
