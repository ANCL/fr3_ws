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
    log_.open(sdf->Get<std::string>("output_file"));
    if(!log_) throw std::runtime_error("Cannot open seven-axis contact CSV");
    log_ << std::setprecision(17) << "sim_time_s,px_m,py_m,pz_m,vx_mps,vy_mps,vz_mps,force_N,force_min_N,force_max_N\n";
  }
  void PreUpdate(const gz::sim::UpdateInfo& info,gz::sim::EntityComponentManager& ecm) override {
    if(info.paused) return;
    const double t=std::chrono::duration<double>(info.simTime).count();
    // Time is published even in the no-contact experiment.
    ecm.Component<Fic1PhysicsTime>(base_)->Data()=t;
    if(++steps_<3) return;
    franka::RobotState state{};
    state.F_T_EE=state.EE_T_K={1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1};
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
    const double depth=0.2-p.z();
    const double f=enabled_ && depth>0 ? std::max(0.0,1e6*depth-1e3*v.z()) : 0;
    // Apply at flange on link7. The spatial moment shifts from the link origin.
    const auto lpa=model_->pose(franka::Frame::kJoint7,state);
    const Eigen::Vector3d arm=p-Eigen::Vector3d(lpa[12],lpa[13],lpa[14]);
    const Eigen::Vector3d moment=arm.cross(Eigen::Vector3d(0,0,f));
    link_.AddWorldWrench(ecm,{0,0,f},{moment.x(),moment.y(),moment.z()});
    fmin_=std::min(fmin_,f); fmax_=std::max(fmax_,f);
    if(t+1e-10>=next_) {
      log_ << t << ',' << p.x() << ',' << p.y() << ',' << p.z() << ','
           << v.x() << ',' << v.y() << ',' << v.z() << ',' << f << ',' << fmin_ << ',' << fmax_ << '\n';
      fmin_=1e300; fmax_=0; next_=t+0.001;
      if(++rows_%100==0) log_.flush();
    }
  }
 private:
  std::unique_ptr<franka::Model> model_; gz::sim::Link link_;
  gz::sim::Entity base_; std::array<gz::sim::Entity,7> joints_;
  std::ofstream log_; bool enabled_=true; unsigned steps_=0,rows_=0;
  double next_=0,fmin_=1e300,fmax_=0;
};
}
GZ_ADD_PLUGIN(fr3_hmfc::Fic1SevenContact,gz::sim::System,
              fr3_hmfc::Fic1SevenContact::ISystemConfigure,fr3_hmfc::Fic1SevenContact::ISystemPreUpdate)
