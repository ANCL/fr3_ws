#include <algorithm>
#include <fstream>
#include <iomanip>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include "fr3_hmfc/fic1_physics_time.hpp"

namespace fr3_hmfc {
class Fic1Contact : public gz::sim::System, public gz::sim::ISystemConfigure,
                    public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override {
    link_ = gz::sim::Link(gz::sim::Model(entity).LinkByName(ecm, "fr3_link4"));
    joint2_ = gz::sim::Model(entity).JointByName(ecm, "fr3_joint2");
    joint4_ = gz::sim::Model(entity).JointByName(ecm, "fr3_joint4");
    if (link_.Entity() == gz::sim::kNullEntity) throw std::runtime_error("Missing contact link");
    if (!ecm.Component<Fic1PhysicsTime>(link_.Entity()))
      ecm.CreateComponent(link_.Entity(), Fic1PhysicsTime(0));
    offset_ = sdf->Get<gz::math::Vector3d>("tip_offset");
    log_.open(sdf->Get<std::string>("output_file"));
    if (!log_) throw std::runtime_error("Cannot open contact CSV");
    log_ << std::setprecision(17) << "sim_time_s,px_m,py_m,pz_m,vx_mps,vy_mps,vz_mps,force_N,"
         << "force_min_N,force_max_N,zero_effort_steps\n";
  }
  void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override {
    if (info.paused) return;
    const double t = std::chrono::duration<double>(info.simTime).count();
    ecm.Component<Fic1PhysicsTime>(link_.Entity())->Data() = t;
    // Joint initial positions are installed by gz_ros2_control on the first iteration.
    if (++steps_ < 3) return;
    const double q2 = ecm.Component<gz::sim::components::JointPosition>(joint2_)->Data().at(0);
    const double q4 = ecm.Component<gz::sim::components::JointPosition>(joint4_)->Data().at(0);
    const double dq2 = ecm.Component<gz::sim::components::JointVelocity>(joint2_)->Data().at(0);
    const double dq4 = ecm.Component<gz::sim::components::JointVelocity>(joint4_)->Data().at(0);
    // Link pose/velocity components are cached at low speed; joint states retain physics precision.
    const double a = std::atan2(0.316, 0.0825) - q2;
    const double b = std::atan2(0.472, 0.0245) - q2 + q4;
    const double l1 = std::hypot(0.316, 0.0825), l2 = std::hypot(0.472, 0.0245);
    const gz::math::Vector3d p(l1*std::cos(a)+l2*std::cos(b), 0,
                              0.333+l1*std::sin(a)+l2*std::sin(b));
    const gz::math::Vector3d velocity(l1*std::sin(a)*dq2+l2*std::sin(b)*(dq2-dq4), 0,
                                    -l1*std::cos(a)*dq2+l2*std::cos(b)*(-dq2+dq4));
    const double depth = 0.2 - p.Z();
    const double f = depth > 0 ? std::max(0.0, 1e6 * depth - 1e3 * velocity.Z()) : 0;
    force_min_ = std::min(force_min_, f); force_max_ = std::max(force_max_, f);
    for (auto joint : {joint2_, joint4_}) {
      const auto* command = ecm.Component<gz::sim::components::JointForceCmd>(joint);
      if (!command || command->Data().empty() || command->Data()[0] == 0) ++zero_effort_steps_;
    }
    const gz::math::Vector3d force(0, 0, f);
    const auto rotation = gz::math::Quaterniond(-M_PI/2, 0, 0) * gz::math::Quaterniond(0, 0, q2) *
                          gz::math::Quaterniond(M_PI, 0, 0) * gz::math::Quaterniond(0, 0, q4);
    link_.AddWorldWrench(ecm, force, rotation.RotateVector(offset_).Cross(force));
    if (t + 1e-10 >= next_log_) {
      log_ << t << ',' << p.X() << ',' << p.Y() << ',' << p.Z() << ','
           << velocity.X() << ',' << velocity.Y() << ',' << velocity.Z() << ',' << f << ','
           << force_min_ << ',' << force_max_ << ',' << zero_effort_steps_ << '\n';
      force_min_ = 1e300; force_max_ = 0;
      next_log_ = t + 0.001;
      if (++rows_ % 100 == 0) log_.flush();
    }
  }
 private:
  gz::sim::Link link_;
  gz::math::Vector3d offset_;
  std::ofstream log_;
  unsigned steps_ = 0, rows_ = 0;
  double next_log_ = 0;
  double force_min_ = 1e300, force_max_ = 0;
  gz::sim::Entity joint2_ = gz::sim::kNullEntity, joint4_ = gz::sim::kNullEntity;
  unsigned zero_effort_steps_ = 0;
};
}  // namespace fr3_hmfc
GZ_ADD_PLUGIN(fr3_hmfc::Fic1Contact, gz::sim::System,
              fr3_hmfc::Fic1Contact::ISystemConfigure, fr3_hmfc::Fic1Contact::ISystemPreUpdate)
