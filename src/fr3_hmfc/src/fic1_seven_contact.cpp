#include "fr3_hmfc/fic1_model.hpp"
#include "fr3_hmfc/fic1_physics_time.hpp"
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <iomanip>

namespace fr3_hmfc {
class Fic1SevenContact : public gz::sim::System, public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity& entity,const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm,gz::sim::EventManager&) override {
    const gz::sim::Model robot(entity);
    base_=robot.LinkByName(ecm,"fr3_link0"); link_=gz::sim::Link(robot.LinkByName(ecm,"fr3_link7"));
    if (!ecm.Component<Fic1PhysicsTime>(base_)) ecm.CreateComponent(base_,Fic1PhysicsTime(0));
    for(int i=0;i<7;++i) joints_[i]=robot.JointByName(ecm,"fr3_joint"+std::to_string(i+1));
    model_=std::make_unique<franka::Model>(read_file(sdf->Get<std::string>("model_urdf")));
    enabled_=sdf->Get<bool>("contact_enabled");
    tcp_z_=sdf->Get<double>("tool_tcp_z",0).first;
    radius_=sdf->Get<double>("sphere_radius",0).first;
    plane_z_=sdf->Get<double>("plane_z",0.2).first;
    stem_start_=sdf->Get<double>("stem_start_z",0).first;
    stem_end_=sdf->Get<double>("stem_end_z",0.07).first;
    stem_radius_=sdf->Get<double>("stem_radius",0.008).first;
    log_.open(sdf->Get<std::string>("output_file"));
    if(!log_) throw std::runtime_error("Cannot open seven-axis contact CSV");
    log_ << std::setprecision(17) << "sim_time_s,px_m,py_m,pz_m,vx_mps,vy_mps,vz_mps,force_N,force_min_N,force_max_N,contact_z_m,flange_z_m,stem_clearance_min_m,joint_speed_l1_max_radps\n";
  }
  void PreUpdate(const gz::sim::UpdateInfo& info,gz::sim::EntityComponentManager& ecm) override {
    if(info.paused) return;
    const double t=std::chrono::duration<double>(info.simTime).count();
    // Time is published even in the no-contact experiment.
    ecm.Component<Fic1PhysicsTime>(base_)->Data()=t;
    if(++steps_<3) return;
    franka::RobotState state{};
    state.F_T_EE=state.EE_T_K={1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1};
    state.F_T_EE[14]=tcp_z_;
    for(int i=0;i<7;++i) {
      const auto* q=ecm.Component<gz::sim::components::JointPosition>(joints_[i]);
      const auto* dq=ecm.Component<gz::sim::components::JointVelocity>(joints_[i]);
      if(!q || !dq || q->Data().empty() || dq->Data().empty()) return;
      state.q[i]=q->Data()[0]; state.dq[i]=dq->Data()[0];
    }
    const auto pa=model_->pose(franka::Frame::kEndEffector,state);
    const auto ja=model_->zeroJacobian(franka::Frame::kEndEffector,state);
    const Eigen::Vector3d p(pa[12],pa[13],pa[14]);
    const Eigen::Vector3d v=Eigen::Map<const Eigen::Matrix<double,6,7>>(ja.data()).topRows<3>()*
                            Eigen::Map<const Eigen::Matrix<double,7,1>>(state.dq.data());
    const double depth=plane_z_+radius_-p.z();
    const double f=enabled_ && depth>0 ? std::max(0.0,1e6*depth-1e3*v.z()) : 0;
    // Sphere normal force passes through its center; shift its wrench to link7.
    const auto lpa=model_->pose(franka::Frame::kJoint7,state);
    const Eigen::Vector3d arm=p-Eigen::Vector3d(lpa[12],lpa[13],lpa[14]);
    const Eigen::Vector3d moment=arm.cross(Eigen::Vector3d(0,0,f));
    link_.AddWorldWrench(ecm,{0,0,f},{moment.x(),moment.y(),moment.z()});
    const auto flange=model_->pose(franka::Frame::kFlange,state);
    if(radius_>0) {
      const double zaxis=flange[10];
      const double stem_bottom=flange[14]+std::min(stem_start_*zaxis,stem_end_*zaxis)
          -stem_radius_*std::sqrt(std::max(0.0,1-zaxis*zaxis));
      stem_min_=std::min(stem_min_,stem_bottom-plane_z_);
    }
    double speed=0;
    for(double dq:state.dq) speed+=std::abs(dq);
    speed_max_=std::max(speed_max_,speed);
    fmin_=std::min(fmin_,f); fmax_=std::max(fmax_,f);
    if(t+1e-10>=next_) {
      log_ << t << ',' << p.x() << ',' << p.y() << ',' << p.z() << ','
           << v.x() << ',' << v.y() << ',' << v.z() << ',' << f << ',' << fmin_ << ',' << fmax_ << ','
           << p.z()-radius_ << ',' << flange[14] << ',' << (radius_>0?stem_min_:0) << ',' << speed_max_ << '\n';
      fmin_=1e300; fmax_=0; stem_min_=1e300; speed_max_=0; next_=t+0.001;
      if(++rows_%100==0) log_.flush();
    }
  }
 private:
  std::unique_ptr<franka::Model> model_; gz::sim::Link link_;
  gz::sim::Entity base_; std::array<gz::sim::Entity,7> joints_;
  std::ofstream log_; bool enabled_=true; unsigned steps_=0,rows_=0;
  double next_=0,fmin_=1e300,fmax_=0;
  double tcp_z_=0,radius_=0,stem_min_=1e300,speed_max_=0;
  double plane_z_=0.2,stem_start_=0,stem_end_=0.07,stem_radius_=0.008;
};
}
GZ_ADD_PLUGIN(fr3_hmfc::Fic1SevenContact,gz::sim::System,
              fr3_hmfc::Fic1SevenContact::ISystemConfigure,fr3_hmfc::Fic1SevenContact::ISystemPreUpdate)
