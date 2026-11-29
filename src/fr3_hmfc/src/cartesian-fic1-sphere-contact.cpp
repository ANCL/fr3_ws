#include "fr3_hmfc/model_urdf.hpp"
#include <Eigen/Dense>
#include <franka/model.h>
#include <franka/robot_state.h>
#include "fr3_hmfc/fic1_physics_time.hpp"
#include "fr3_hmfc/analytic_contact_force.hpp"
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <iomanip>

namespace fr3_hmfc {
class Fic1Contact : public gz::sim::System, public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity& entity,const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm,gz::sim::EventManager&) override {
    const gz::sim::Model robot(entity);
    base_=robot.LinkByName(ecm,"fr3_link0"); link_=gz::sim::Link(robot.LinkByName(ecm,"fr3_link7"));
    if (!ecm.Component<Fic1PhysicsTime>(base_)) ecm.CreateComponent(base_,Fic1PhysicsTime(0));
    ecm.CreateComponent(base_, AnalyticNormalForce(0));
    ecm.CreateComponent(base_, AnalyticTangentialForce(0));
    for(int i=0;i<7;++i) joints_[i]=robot.JointByName(ecm,"fr3_joint"+std::to_string(i+1));
    model_=std::make_unique<franka::Model>(read_file(sdf->Get<std::string>("model_urdf")));
    enabled_=sdf->Get<bool>("contact_enabled");
    tcp_z_=sdf->Get<double>("tool_tcp_z",0).first;
    radius_=sdf->Get<double>("sphere_radius",0).first;
    if (!std::isfinite(tcp_z_) || !std::isfinite(radius_) || radius_<=0)
      throw std::invalid_argument("Sphere contact requires a finite TCP offset and a positive radius");
    plane_z_=sdf->Get<double>("plane_z",0.2).first;
    stem_start_=sdf->Get<double>("stem_start_z",0).first;
    stem_end_=sdf->Get<double>("stem_end_z",0.07).first;
    stem_radius_=sdf->Get<double>("stem_radius",0.008).first;
    friction_mu_=sdf->Get<double>("friction_mu",0).first;
    disturbance_=sdf->Get<double>("tangent_disturbance_N",0).first;
    log_tangent_=friction_mu_>0 || disturbance_>0;
    log_sliding_distance_=sdf->Get<bool>("log_sliding_distance",false).first;
    tangent_stiffness_ = sdf->Get<double>("tangent_stiffness", 2000).first;
    if (!std::isfinite(tangent_stiffness_) || tangent_stiffness_ <= 0)
      throw std::invalid_argument("Tangent stiffness must be finite and positive");
    stiffness_ = sdf->Get<double>("stiffness", 1e6).first;
    damping_ = sdf->Get<double>("damping", 1e3).first;
    if (!std::isfinite(plane_z_) || !std::isfinite(stiffness_) || stiffness_ <= 0 ||
        !std::isfinite(damping_) || damping_ < 0)
      throw std::invalid_argument("Invalid analytic contact plane, stiffness or damping");
    log_.open(sdf->Get<std::string>("output_file"));
    if(!log_) throw std::runtime_error("Cannot open contact CSV");
    log_ << std::setprecision(17) << "sim_time_s,px_m,py_m,pz_m,vx_mps,vy_mps,vz_mps,force_N,force_min_N,force_max_N,contact_z_m,flange_z_m,stem_clearance_min_m,joint_speed_l1_max_radps";
    if (log_tangent_) log_ << ",friction_x_N,friction_y_N,disturbance_x_N,friction_ratio_max,slip_time_s";
    if (log_sliding_distance_) log_ << ",sliding_distance_m";
    log_ << '\n';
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
    const Eigen::Matrix<double,6,1> twist=Eigen::Map<const Eigen::Matrix<double,6,7>>(ja.data())*
        Eigen::Map<const Eigen::Matrix<double,7,1>>(state.dq.data());
    const Eigen::Vector3d v=twist.head<3>();
    const double depth=plane_z_+radius_-p.z();
    const double f=enabled_ && depth>0 ? std::max(0.0,stiffness_*depth-damping_*v.z()) : 0;
    ecm.Component<AnalyticNormalForce>(base_)->Data()=f;
    const Eigen::Vector3d offset(0,0,-radius_);
    const double dt=std::chrono::duration<double>(info.dt).count();
    Eigen::Vector2d friction=Eigen::Vector2d::Zero();
    if (f>0 && friction_mu_>0 && dt>0) {
      const Eigen::Vector3d point_velocity=v+twist.tail<3>().cross(offset);
      // Elastic stick, with a return to the Coulomb disk when the trial shear yields.
      elastic_slip_+=dt*point_velocity.head<2>();
      friction=-tangent_stiffness_*elastic_slip_;
      const double limit=friction_mu_*f, magnitude=friction.norm();
      if (magnitude>limit) {
        friction*=limit/magnitude;
        elastic_slip_=-friction/tangent_stiffness_;
        slip_time_+=dt;
      }
      friction_ratio_=std::max(friction_ratio_,friction.norm()/limit);
    } else {
      elastic_slip_.setZero();
    }
    const double disturbance=disturbance_*(pulse(t-3)-pulse(t-7));
    if (log_sliding_distance_ && f>0 && dt>0) {
      const Eigen::Vector3d point_velocity = v + twist.tail<3>().cross(offset);
      sliding_distance_ += dt*point_velocity.head<2>().norm();
    }
    const Eigen::Vector3d center_force(disturbance,0,f);
    const Eigen::Vector3d tangent_force(friction.x(),friction.y(),0);
    const auto lpa=model_->pose(franka::Frame::kJoint7,state);
    const Eigen::Vector3d arm=p-Eigen::Vector3d(lpa[12],lpa[13],lpa[14]);
    // Normal reaction and test disturbance act through the center. Friction acts at the surface.
    const Eigen::Vector3d moment=arm.cross(center_force)+(arm+offset).cross(tangent_force);
    const Eigen::Vector3d force=center_force+tangent_force;
    ecm.Component<AnalyticTangentialForce>(base_)->Data()=force.x();
    link_.AddWorldWrench(ecm,{force.x(),force.y(),force.z()},{moment.x(),moment.y(),moment.z()});
    const auto flange=model_->pose(franka::Frame::kFlange,state);
    const double zaxis=flange[10];
    const double stem_bottom=flange[14]+std::min(stem_start_*zaxis,stem_end_*zaxis)
        -stem_radius_*std::sqrt(std::max(0.0,1-zaxis*zaxis));
    stem_min_=std::min(stem_min_,stem_bottom-plane_z_);
    double speed=0;
    for(double dq:state.dq) speed+=std::abs(dq);
    speed_max_=std::max(speed_max_,speed);
    fmin_=std::min(fmin_,f); fmax_=std::max(fmax_,f);
    if(t+1e-10>=next_) {
      log_ << t << ',' << p.x() << ',' << p.y() << ',' << p.z() << ','
           << v.x() << ',' << v.y() << ',' << v.z() << ',' << f << ',' << fmin_ << ',' << fmax_ << ','
           << p.z()-radius_ << ',' << flange[14] << ',' << stem_min_ << ',' << speed_max_;
      if (log_tangent_)
        log_ << ',' << friction.x() << ',' << friction.y() << ',' << disturbance
             << ',' << friction_ratio_ << ',' << slip_time_;
      if (log_sliding_distance_) log_ << ',' << sliding_distance_;
      log_ << '\n';
      friction_ratio_=0; slip_time_=0;
      fmin_=1e300; fmax_=0; stem_min_=1e300; speed_max_=0; next_=t+0.001;
      if(++rows_%100==0) log_.flush();
    }
  }
 private:
  static double pulse(double t) {
    const double s=std::clamp(std::min(t,2-t)/0.25,0.0,1.0);
    return s*s*(3-2*s);
  }

  double tangent_stiffness_=2000;
  Eigen::Vector2d elastic_slip_=Eigen::Vector2d::Zero();
  double friction_mu_=0,disturbance_=0,friction_ratio_=0,slip_time_=0;
  bool log_tangent_=false, log_sliding_distance_=false;
  double sliding_distance_=0;
  std::unique_ptr<franka::Model> model_; gz::sim::Link link_;
  gz::sim::Entity base_; std::array<gz::sim::Entity,7> joints_;
  double stiffness_=0, damping_=0;
  std::ofstream log_; bool enabled_=true; unsigned steps_=0,rows_=0;
  double next_=0,fmin_=1e300,fmax_=0;
  double tcp_z_=0,radius_=0,stem_min_=1e300,speed_max_=0;
  double plane_z_=0.2,stem_start_=0,stem_end_=0.07,stem_radius_=0.008;
};
}
GZ_ADD_PLUGIN(fr3_hmfc::Fic1Contact,gz::sim::System,
              fr3_hmfc::Fic1Contact::ISystemConfigure,fr3_hmfc::Fic1Contact::ISystemPreUpdate)
