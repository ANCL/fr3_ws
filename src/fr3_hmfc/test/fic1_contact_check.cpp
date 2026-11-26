#include "fr3_hmfc/fic1_contact.hpp"
#include "fr3_hmfc/ac1e2_estimator.hpp"
#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>
#include "fic1_planar_reference.hpp"
#include "fr3_hmfc/sphere_tool.hpp"
#include <iostream>
#include <random>

void require(bool ok,const char* msg) { if(!ok) throw std::runtime_error(msg); }
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  try {
    const Eigen::Vector2d ep(0.1,0), ev=Eigen::Vector2d::Zero();
    using fr3_hmfc::ac1e2_rate;
    using fr3_hmfc::ac1e2_sector;
    const double pole = 11-std::sqrt(96.0);
    const double expected_rate=2*1.2*pole*0.1;
    require(std::abs(ac1e2_rate(0,2,1.2,ep,ev,pole)-expected_rate)<1e-14 &&
        ac1e2_rate(ac1e2_sector,2,1.2,ep,ev,pole)==0 &&
        ac1e2_rate(-ac1e2_sector,2,1.2,-ep,ev,pole)==0 &&
        ac1e2_rate(-ac1e2_sector,2,1.2,ep,ev,pole)>0 &&
        ac1e2_rate(ac1e2_sector,2,1.2,-ep,ev,pole)<0,"AC1E2 update or interval projection");
    require(argc==3 || argc==4,"Usage: fic1_contact_check model.urdf matlab_checks.csv [loaded_model.urdf]");
    franka::Model lib(fr3_hmfc::read_file(argv[1])); franka_hardware::Model model(&lib);
    const fr3_hmfc::ContactParameters tuning{{36, 25, 22, 0.55, 0.20}, 1, 0.45,
        100, 20, 0.02, 0.45, 0.10, -M_PI/2, 25, 22};
    fr3_hmfc::Fic1Model planar(argv[1]);
    franka::RobotState state{};
    state.F_T_EE=state.EE_T_K={1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1};
    state.O_ddP_O={0,0,-9.81};
    std::ifstream input(argv[2]); std::string line; double worst=0,sigma=1;
    int reference_count=0;
    while(std::getline(input,line)) {
      ++reference_count;
      std::replace(line.begin(),line.end(),',',' '); std::istringstream row(line);
      std::array<double,21>a{}; for(auto& v:a) require(bool(row>>v),"Bad reference row");
      state.q={0,a[1],0,a[2],0,M_PI/2,0}; state.dq={0,a[3],0,a[4],0,0,0};
      const auto out=fr3_hmfc::contact_control(model,state,Eigen::Map<const fr3_hmfc::V7>(state.q.data()),std::max(1.0,a[0]),tuning);
      const auto old=planar.evaluate({a[1],a[2]},{a[3],a[4]},std::max(1.0,a[0]));
      worst=std::max({worst,std::abs(out.raw[1]+out.gravity[1]-old.tau[0]),
                            std::abs(out.raw[3]+out.gravity[3]-old.tau[1])});
      sigma=std::min(sigma,out.sigma);
    }
    require(reference_count==181,"Expected 181 reference states");
    require(worst<1e-9,"Planar reduction mismatch");
    // Independently differentiate FK Jacobian with nonzero motion of all seven joints.
    std::mt19937 gen(4); std::uniform_real_distribution<double>d(-0.02,0.02); double jd_error=0;
    for(int trial=0;trial<50;++trial) {
      for(int i=0;i<7;++i) { state.q[i]+=d(gen); state.dq[i]=d(gen); }
      const auto out=fr3_hmfc::contact_control(model,state,Eigen::Map<const fr3_hmfc::V7>(state.q.data()),2,tuning);
      auto plus=state,minus=state; const double h=1e-5;
      for(int i=0;i<7;++i) { plus.q[i]+=h*state.dq[i]; minus.q[i]-=h*state.dq[i]; }
      auto jp=model.zeroJacobian(franka::Frame::kEndEffector,plus),jm=model.zeroJacobian(franka::Frame::kEndEffector,minus);
      auto c=model.coriolis(state); auto j=model.zeroJacobian(franka::Frame::kEndEffector,state);
      const auto dq=Eigen::Map<const fr3_hmfc::V7>(state.dq.data());
      const Eigen::Vector3d numeric=((Eigen::Map<const fr3_hmfc::J67>(jp.data())-Eigen::Map<const fr3_hmfc::J67>(jm.data()))/(2*h)).topRows<3>()*dq;
      const fr3_hmfc::V7 acc=out.mass.ldlt().solve(out.raw-Eigen::Map<const fr3_hmfc::V7>(c.data())+Eigen::Map<const fr3_hmfc::J67>(j.data()).row(2).transpose()*10);
      const fr3_hmfc::V7 recovered=out.u-out.a*acc;
      jd_error=std::max(jd_error,(Eigen::Vector2d(numeric.x(),numeric.z())-recovered.head<2>()).norm());
    }
    require(jd_error<1e-8,"Jdot directional check failed");
    const bool sphere=argc==4;
    const double normal_position=sphere?0.22:0.2;
    const fr3_hmfc::SphereTool tool{0.08,0.15,0.065,0.00010471666666666667,0.0000176};
    double load_error=0,sphere_jd_error=0,pitch_rate_error=0,pitch_bias_error=0;
    if(sphere) {
      franka::Model loaded(fr3_hmfc::read_file(argv[3]));
      for(int trial=0;trial<50;++trial) {
        state.q={0,0.2860752627411722,0,-2.015620647290006,0,M_PI/2,0};
        for(int i=0;i<7;++i) {state.q[i]+=d(gen);state.dq[i]=d(gen);}
        tool.apply(state);
        auto embedded=state;embedded.m_total=0;embedded.I_total.fill(0);embedded.F_x_Ctotal.fill(0);
        const auto ma=model.mass(state), mb=loaded.mass(embedded);
        const auto ca=model.coriolis(state),cb=loaded.coriolis(embedded);
        const auto ga=model.gravity(state),gb=loaded.gravity(embedded);
        for(int i=0;i<49;++i) load_error=std::max(load_error,std::abs(ma[i]-mb[i]));
        for(int i=0;i<7;++i) load_error=std::max({load_error,std::abs(ca[i]-cb[i]),std::abs(ga[i]-gb[i])});
        const auto out=fr3_hmfc::contact_control(model,state,Eigen::Map<const fr3_hmfc::V7>(state.q.data()),2,tuning,10,9.98,normal_position);
        auto plus=state,minus=state;const double h=1e-5;
        for(int i=0;i<7;++i) {plus.q[i]+=h*state.dq[i];minus.q[i]-=h*state.dq[i];}
        const auto jp=model.zeroJacobian(franka::Frame::kEndEffector,plus),jm=model.zeroJacobian(franka::Frame::kEndEffector,minus);
        const auto j=model.zeroJacobian(franka::Frame::kEndEffector,state);
        const Eigen::Vector3d numeric=((Eigen::Map<const fr3_hmfc::J67>(jp.data())-Eigen::Map<const fr3_hmfc::J67>(jm.data()))/(2*h)).topRows<3>()*Eigen::Map<const fr3_hmfc::V7>(state.dq.data());
        const fr3_hmfc::V7 acc=out.mass.ldlt().solve(out.raw-Eigen::Map<const fr3_hmfc::V7>(ca.data())+Eigen::Map<const fr3_hmfc::J67>(j.data()).row(2).transpose()*10);
        const fr3_hmfc::V7 recovered=out.u-out.a*acc;
        sphere_jd_error=std::max(sphere_jd_error,(Eigen::Vector2d(numeric.x(),numeric.z())-recovered.head<2>()).norm());
        require(std::abs(out.pd.y()-0.22)<1e-14,"Sphere normal reference mismatch");
        const fr3_hmfc::V7 hold = Eigen::Map<const fr3_hmfc::V7>(state.q.data());
        const auto fic = fr3_hmfc::contact_control(model,state,hold,18,tuning,10,9.98,normal_position,nullptr,0,true);
        const int row = fr3_hmfc::fic2a3_pitch_row;
        constexpr double pitch_step = 1e-3;
        for (int i=0; i<7; ++i) {
          plus.q[i] = state.q[i] + pitch_step * state.dq[i];
          minus.q[i] = state.q[i] - pitch_step * state.dq[i];
        }
        const auto pitch = [&model](const auto& sample) {
          const auto pose = model.pose(franka::Frame::kEndEffector, sample);
          return std::atan2(pose[10], pose[8]);
        };
        const fr3_hmfc::V7 fic_acc = fic.mass.ldlt().solve(fic.raw-fic.coriolis +
            Eigen::Map<const fr3_hmfc::J67>(j.data()).row(2).transpose()*10);
        const double rate = (pitch(plus)-pitch(minus))/(2*pitch_step);
        const double bias = (pitch(plus)+pitch(minus)-2*pitch(state))/(pitch_step*pitch_step);
        pitch_rate_error = std::max({pitch_rate_error, std::abs(fic.pitch_velocity-rate),
          std::abs(fic.a.row(row).dot(Eigen::Map<const fr3_hmfc::V7>(state.dq.data()))-rate)});
        pitch_bias_error = std::max(pitch_bias_error, std::abs(fic.u[row]-fic.a.row(row).dot(fic_acc)-bias));
        require(std::abs(fic.pd.x()-0.65)<1e-14 && std::abs(fic.pd.y()-0.22)<1e-14 &&
                std::abs(fic.vd.x()-0.010416666666666667)<1e-14,"FIC2A3 intrinsic conversion mismatch");
      }
      require(load_error<1e-10,"URDF tool and RobotState payload differ");
      require(sphere_jd_error<1e-8,"Sphere Jdot directional check failed");
      require(pitch_rate_error<1e-8 && pitch_bias_error<1e-8,"FIC2A3 pitch directional check failed");
      std::cout << "PASS: FIC2A3 intrinsic conversion, pitch rate error " << pitch_rate_error
                << ", pitch bias error " << pitch_bias_error << '\n';
    }
    // Actual controller lifecycle against the official model/state ABI, no network backend.
    state.q={0,0.37636433053379836,0,-2.1381269133226724,0,M_PI/2,0}; state.dq.fill(0);
    if(sphere) {
      state.q={0,0.2860752627411722,0,-2.015620647290006,0,M_PI/2,0};tool.apply(state);
    }
    const auto initial=fr3_hmfc::contact_control(model,state,Eigen::Map<const fr3_hmfc::V7>(state.q.data()),0,tuning,10,9.98,normal_position);
    const auto jac=model.zeroJacobian(franka::Frame::kEndEffector,state);
    const auto coriolis=model.coriolis(state);
    require(std::abs(initial.force_command-9.98)<1e-12,"Initial preload force mismatch");
    require((initial.raw-Eigen::Map<const fr3_hmfc::V7>(coriolis.data())+
        Eigen::Map<const fr3_hmfc::J67>(jac.data()).row(2).transpose()*9.98).norm()<1e-9,"Preload support is not balanced");
    if (sphere) {
      using fr3_hmfc::V7;
      fr3_hmfc::Iac1Estimator estimator;
      const V7 hold=Eigen::Map<const V7>(state.q.data());
      auto moving=state;
      moving.dq[1]=0.1;
      const auto a=fr3_hmfc::contact_control(model,moving,hold,2,tuning,10,9.98,normal_position,&estimator);
      const auto nominal=fr3_hmfc::contact_control(model,moving,hold,2,tuning,10,9.98,normal_position);
      const double theta=-M_PI/9;
      const fr3_hmfc::J67 j=Eigen::Map<const fr3_hmfc::J67>(jac.data());
      require(std::abs(estimator.bar_theta-theta)<1e-12 && std::abs(estimator.beta)>1e-4,
              "IAC1 initial effective angle at nonzero momentum");
      require((a.raw-nominal.raw-10*(std::sin(theta)*j.row(0).transpose()+
                  (1-std::cos(theta))*j.row(2).transpose())).norm()<1e-12,"IAC1 force direction");
      const auto feedback=fr3_hmfc::contact_control(model,moving,hold,2,tuning,10,9.98,
          normal_position,&estimator,0,false,-2);
      require((feedback.raw-a.raw+2*(std::sin(theta)*j.row(0).transpose()-
                  std::cos(theta)*j.row(2).transpose())).norm()<1e-12 &&
              std::abs(feedback.force_command-8)<1e-12,"IAC1E2 direct force feedback");
      constexpr double dt=0.001, force=10;
      const double drift=a.tangent_basis.dot(a.raw-a.coriolis);
      estimator.set_drift(drift,force);
      moving.q[1]+=dt*moving.dq[1];
      moving.dq[1]+=0.002;
      const auto b=fr3_hmfc::contact_control(model,moving,hold,2+dt,tuning,10,9.98,normal_position,&estimator,dt);
      const double expected=theta+estimator.gamma*(dt*(drift-force*std::sin(theta))-
              0.002*(b.mass*b.tangent_basis)[1]);
      require(std::abs(estimator.bar_theta-expected)<1e-12,"IAC1 discrete momentum balance");
      std::cout << "PASS: IAC1 nonzero-momentum initialization, force sign and discrete momentum balance\n";
    }
    Eigen::Map<fr3_hmfc::V7>(state.tau_J_d.data())=initial.raw;
    realtime_tools::RealtimeThreadSafeBox<franka::RobotState> box(state); auto* boxptr=&box; auto* modelptr=&model;
    double robot_time=0; std::array<double,7> commands{};
    std::vector<hardware_interface::StateInterface> states;
    std::vector<hardware_interface::CommandInterface> command_handles;
    for(int i=0;i<7;++i) {
      std::string name="fr3_joint"+std::to_string(i+1);
      states.emplace_back(name,"position",&state.q[i]); states.emplace_back(name,"velocity",&state.dq[i]);
      states.emplace_back(name,"effort",&state.tau_J[i]); command_handles.emplace_back(name,"effort",&commands[i]);
    }
    states.emplace_back("fr3","robot_time",&robot_time);
    states.emplace_back("fr3","robot_model",reinterpret_cast<double*>(&modelptr));
    states.emplace_back("fr3","robot_state",reinterpret_cast<double*>(&boxptr));
    std::vector<hardware_interface::LoanedStateInterface> loans;
    std::vector<hardware_interface::LoanedCommandInterface> cmdloans;
    for(auto& s:states) loans.emplace_back(s);
    for(auto& c:command_handles) cmdloans.emplace_back(c);
    pluginlib::ClassLoader<controller_interface::ControllerInterface> loader("controller_interface","controller_interface::ControllerInterface");
    auto controller=loader.createSharedInstance("fr3_hmfc/Fic1Controller");
    const std::vector<rclcpp::Parameter> overrides{
      {"initial_normal_force", 9.98}, {"normal_position", normal_position}, {"desired_force", 10.0},
      {"iac1", false}, {"fic2a3", false}, {"stationary_reference", false},
      {"force_gain", 0.0}, {"ac1e2_gain", 0.0}, {"initial_angle_deg", -20.0}, {"adaptation_gain", 0.2},
      {"duration_s", tuning.motion.duration}, {"motion_kp", tuning.motion.kp}, {"motion_kv", tuning.motion.kv},
      {"reference_x_m", tuning.motion.reference_x}, {"travel_m", tuning.motion.travel},
      {"startup_s", tuning.startup}, {"stationary_x_m", tuning.stationary_x},
      {"posture_kp", tuning.posture_kp}, {"posture_kv", tuning.posture_kv},
      {"min_task_singular_value", tuning.min_task_singular_value},
      {"surface_origin_x_m", tuning.surface_origin_x}, {"surface_reference_m", tuning.surface_reference},
      {"pitch_reference_rad", tuning.pitch_reference}, {"pitch_kp", tuning.pitch_kp}, {"pitch_kv", tuning.pitch_kv},
      {"calibration_perturbation_s", 2.0}, {"activation_speed_rad_s", 0.05},
      {"contact_loss_clearance_m", 0.002}, {"max_sample_period_s", 0.0021},
      {"max_snapshot_age_s", 0.0011}, {"torque_rate_Nm_s", 1000.0},
      {"effort_limits_Nm", std::vector<double>{87, 87, 87, 87, 12, 12, 12}},
      {"speed_limits_rad_s", std::vector<double>{2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26}},
      {"position_lower_rad", std::vector<double>{-2.9007,-1.8361,-2.9007,-3.077,-2.8763,0.4398,-3.0508}},
      {"position_upper_rad", std::vector<double>{2.9007,1.8361,2.9007,-0.1169,2.8763,4.6216,3.0508}},
    };
    require(controller->init("fic1_fixture", "", 1000, "", rclcpp::NodeOptions().parameter_overrides(overrides))
        == controller_interface::return_type::OK, "Init failed");
    require(controller->command_interface_configuration().names.size()==7,"Command count");
    require(controller->state_interface_configuration().names.size()==24,"State count");
    require(controller->on_configure(rclcpp_lifecycle::State())==controller_interface::CallbackReturn::SUCCESS,"Configure failed");
    controller->assign_interfaces(std::move(cmdloans),std::move(loans));
    require(controller->on_activate(rclcpp_lifecycle::State())==controller_interface::CallbackReturn::SUCCESS,"Activate failed");
    require((Eigen::Map<const fr3_hmfc::V7>(commands.data())-initial.raw).norm()<1e-12,"First command does not match initial support");
    for(int k=1;k<=1200;++k) {
      robot_time=k*0.001; state.time=franka::Duration(k); box.set(state);
      require(controller->update(rclcpp::Time(0),rclcpp::Duration(0,1000000))==controller_interface::return_type::OK,"Update failed");
      if(k%100==0) {
        const auto expected_ramp=fr3_hmfc::contact_control(model,state,Eigen::Map<const fr3_hmfc::V7>(state.q.data()),robot_time,tuning,10,9.98,normal_position);
        require((Eigen::Map<const fr3_hmfc::V7>(commands.data())-expected_ramp.raw).norm()<1e-9,"Smooth preload transition mismatch");
      }
      state.tau_J_d=commands;
    }
    const auto expected=fr3_hmfc::contact_control(model,state,Eigen::Map<const fr3_hmfc::V7>(state.q.data()),robot_time,tuning,10,0,normal_position);
    require((Eigen::Map<const fr3_hmfc::V7>(commands.data())-expected.raw).norm()<1e-9,"Plugin command order/output mismatch");
    require(controller->update(rclcpp::Time(0),rclcpp::Duration(0,1000000))==controller_interface::return_type::ERROR,"Repeated time not rejected");
    for(double c:commands) require(c==0,"Fault command release failed");
    controller->on_deactivate(rclcpp_lifecycle::State());
    require(controller->on_activate(rclcpp_lifecycle::State())==controller_interface::CallbackReturn::SUCCESS,"Reactivation failed");
    robot_time+=0.001; state.time=franka::Duration(1201); state.q[0]+=0.001;
    require(controller->update(rclcpp::Time(0),rclcpp::Duration(0,1000000))==controller_interface::return_type::ERROR,"Stale state not rejected");
    box.set(state); controller->on_deactivate(rclcpp_lifecycle::State());
    require(controller->on_activate(rclcpp_lifecycle::State())==controller_interface::CallbackReturn::SUCCESS,"Second reactivation failed");
    state.q[4]=3.0; robot_time+=0.001; state.time=franka::Duration(1202); box.set(state);
    require(controller->update(rclcpp::Time(0),rclcpp::Duration(0,1000000))==controller_interface::return_type::ERROR,"Wrist limit not rejected");
    controller->on_deactivate(rclcpp_lifecycle::State()); controller->release_interfaces();
    std::cout << "PASS: planar reduction " << worst << ", sigma_min " << sigma << ", Jdot error " << jd_error
              << "; loaded URDF/payload error " << load_error << ", sphere Jdot error " << sphere_jd_error
              << "; 7 command / 24 state interfaces; lifecycle, explicit snapshots, order, preload-balanced first command, smooth transition, reactivation, repeated-time/stale-state/wrist-limit faults\n";
  } catch(const std::exception& e) { std::cerr<<e.what()<<'\n';rclcpp::shutdown();return 1; }
  rclcpp::shutdown();return 0;
}
