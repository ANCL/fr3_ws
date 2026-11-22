#include "fr3_hmfc/fic1_seven.hpp"
#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>
#include "fr3_hmfc/fic1_model.hpp"
#include <iostream>
#include <random>

void require(bool ok,const char* msg) { if(!ok) throw std::runtime_error(msg); }
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  try {
    require(argc==3,"Usage: fic1_seven_check model.urdf matlab_checks.csv");
    franka::Model lib(fr3_hmfc::read_file(argv[1])); franka_hardware::Model model(&lib);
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
      const auto out=fr3_hmfc::seven_control(model,state,Eigen::Map<const fr3_hmfc::V7>(state.q.data()),std::max(1.0,a[0]));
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
      const auto out=fr3_hmfc::seven_control(model,state,Eigen::Map<const fr3_hmfc::V7>(state.q.data()),2);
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
    // Actual controller lifecycle against the official model/state ABI, no network backend.
    state.q={0,0.37636433053379836,0,-2.1381269133226724,0,M_PI/2,0}; state.dq.fill(0);
    const auto initial=fr3_hmfc::seven_control(model,state,Eigen::Map<const fr3_hmfc::V7>(state.q.data()),0,10,9.98);
    const auto jac=model.zeroJacobian(franka::Frame::kEndEffector,state);
    const auto coriolis=model.coriolis(state);
    require(std::abs(initial.force_command-9.98)<1e-12,"Initial preload force mismatch");
    require((initial.raw-Eigen::Map<const fr3_hmfc::V7>(coriolis.data())+
        Eigen::Map<const fr3_hmfc::J67>(jac.data()).row(2).transpose()*9.98).norm()<1e-9,"Preload support is not balanced");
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
    auto controller=loader.createSharedInstance("fr3_hmfc/Fic1SevenController");
    require(controller->init("fic1_fixture","",1000,"",rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("initial_normal_force",9.98)}))==controller_interface::return_type::OK,"Init failed");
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
        const auto expected_ramp=fr3_hmfc::seven_control(model,state,Eigen::Map<const fr3_hmfc::V7>(state.q.data()),robot_time,10,9.98);
        require((Eigen::Map<const fr3_hmfc::V7>(commands.data())-expected_ramp.raw).norm()<1e-9,"Smooth preload transition mismatch");
      }
      state.tau_J_d=commands;
    }
    const auto expected=fr3_hmfc::seven_control(model,state,Eigen::Map<const fr3_hmfc::V7>(state.q.data()),robot_time);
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
              << "; 7 command / 24 state interfaces; lifecycle, explicit snapshots, order, preload-balanced first command, smooth transition, reactivation, repeated-time/stale-state/wrist-limit faults\n";
  } catch(const std::exception& e) { std::cerr<<e.what()<<'\n';rclcpp::shutdown();return 1; }
  rclcpp::shutdown();return 0;
}
