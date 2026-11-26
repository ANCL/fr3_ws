#pragma once
#include "fr3_hmfc/cartesian_reference.hpp"
#include "fr3_hmfc/fic2a3_task.hpp"
#include "fr3_hmfc/iac1_estimator.hpp"
#include <Eigen/Dense>
#include <franka_hardware/model.hpp>
#include <franka/robot_state.h>
#include <algorithm>
#include <stdexcept>

namespace fr3_hmfc {
using V7 = Eigen::Matrix<double, 7, 1>;
using M7 = Eigen::Matrix<double, 7, 7>;
using J67 = Eigen::Matrix<double, 6, 7>;
constexpr std::array<int, 5> held{0, 2, 4, 5, 6};
struct ContactParameters {
  CartesianMotion motion;
  double startup, stationary_x;
  double posture_kp, posture_kv, min_task_singular_value;
  double surface_origin_x, surface_reference, pitch_reference, pitch_kp, pitch_kv;
};
struct IntrinsicReference {
  Eigen::Vector2d anchor;
  CartesianReference reference;
  Iac1Estimator* estimator = nullptr;
};

struct ContactOutput {
  V7 raw, gravity, u;
  V7 tangent_basis = V7::Zero();
  V7 coriolis, momentum_row;
  Eigen::Vector3d p, v;
  Eigen::Vector2d pd, vd, force_input;
  M7 mass, a;
  double sigma, force_command;
  double tangent_gain = 0, force_slope = 0, bd = 0;
  double pitch = 0, pitch_velocity = 0;
};
inline ContactOutput contact_control(const franka_hardware::Model& model,
    const franka::RobotState& state, const V7& hold, double t, const ContactParameters& parameters, double fd = 10,
    double initial_force = 0, double normal_position = 0.2,
    Iac1Estimator* estimator = nullptr, double dt = 0, bool fic2a3 = false,
    double force_correction = 0, double initial_angle = Iac1Estimator::initial_angle,
    double force_angle = 0, bool stationary_reference = false,
    const IntrinsicReference* intrinsic = nullptr) {
  const V7 q = Eigen::Map<const V7>(state.q.data());
  const V7 dq = Eigen::Map<const V7>(state.dq.data());
  if (!q.allFinite() || !dq.allFinite() || !std::isfinite(t))
    throw std::runtime_error("Nonfinite state");
  ContactOutput o;
  const auto ma = model.mass(state);
  const auto ja = model.zeroJacobian(franka::Frame::kEndEffector, state);
  const auto ca = model.coriolis(state), ga = model.gravity(state);
  const auto pa = model.pose(franka::Frame::kEndEffector, state);
  o.mass = Eigen::Map<const M7>(ma.data());
  const J67 j = Eigen::Map<const J67>(ja.data());
  o.p = {pa[12], pa[13], pa[14]}; o.v = j.topRows<3>() * dq;
  o.gravity = Eigen::Map<const V7>(ga.data());
  o.coriolis = Eigen::Map<const V7>(ca.data());
  o.a.setZero(); o.a.row(0) = j.row(0); o.a.row(1) = j.row(2);
  for (int k=0; k<5; ++k) o.a(k+2, held[k]) = 1;
  // Geometric Jdot*dq uses joint origins and preceding angular/linear velocity.
  Eigen::Vector3d jd = Eigen::Vector3d::Zero(), omega = jd, angular_bias = jd;
  std::array<Eigen::Vector3d, 7> origins;
  for (int i=0; i<7; ++i) {
    const auto pose = model.pose(static_cast<franka::Frame>(i), state);
    origins[i] = {pose[12], pose[13], pose[14]};
    Eigen::Vector3d vi = Eigen::Vector3d::Zero();
    for (int k=0; k<i; ++k)
      vi += j.block<3,1>(3,k).cross(origins[i]-origins[k])*dq[k];
    const Eigen::Vector3d axis = j.block<3,1>(3,i);
    const Eigen::Vector3d axis_rate = omega.cross(axis);
    jd += (axis_rate.cross(o.p-origins[i]) + axis.cross(o.v-vi))*dq[i];
    if (fic2a3) angular_bias += axis_rate * dq[i];
    omega += axis*dq[i];
  }
  const auto& motion = parameters.motion;
  const auto reference = cartesian_reference(motion, stationary_reference ? 0 : t);
  o.pd = {fic2a3 ? parameters.surface_origin_x + (parameters.surface_reference + reference.travel) :
          (stationary_reference ? parameters.stationary_x : motion.reference_x) + reference.travel,
          normal_position};
  o.vd = {reference.velocity, 0};
  const Eigen::Vector2d ad(reference.acceleration, 0);
  const double startup = smooth(t / parameters.startup);
  o.u.head<2>() = startup*(ad+motion.kv*(o.vd-Eigen::Vector2d(o.v.x(),o.v.z()))+
                              motion.kp*(o.pd-Eigen::Vector2d(o.p.x(),o.p.z())));
  for (int k=0; k<5; ++k)
    o.u[k+2] = parameters.posture_kp*(hold[held[k]]-q[held[k]])-parameters.posture_kv*dq[held[k]];
  V7 bias = V7::Zero(); bias[0]=jd.x(); bias[1]=jd.z();
  if (fic2a3) {
    const auto pitch = fic2a3_pitch(Eigen::Map<const Eigen::Vector3d>(pa.data()+8), omega, angular_bias);
    o.pitch = pitch.position;
    o.pitch_velocity = pitch.velocity;
    o.a.row(fic2a3_pitch_row) = pitch.angular_gradient.transpose() * j.bottomRows<3>();
    bias[fic2a3_pitch_row] = pitch.bias;
    const double error = parameters.pitch_reference - pitch.position;
    o.u[fic2a3_pitch_row] = startup * (parameters.pitch_kp * error - parameters.pitch_kv * pitch.velocity);
  }
  const Eigen::JacobiSVD<M7> svd(o.a);
  o.sigma = svd.singularValues()[6];
  if (o.sigma < parameters.min_task_singular_value) throw std::runtime_error("task mapping near singularity");
  const auto mapping = o.a.partialPivLu();
  if (intrinsic) {
    const Eigen::Matrix<double, 2, 7> jacobian = o.a.topRows<2>();
    const Eigen::Matrix<double, 7, 2> mobility_columns = o.mass.ldlt().solve(jacobian.transpose());
    const Eigen::Matrix2d mobility = jacobian * mobility_columns;
    const Eigen::Matrix2d inertia = mobility.inverse();
    o.momentum_row = jacobian.transpose() * inertia.col(0);
    o.tangent_basis = mobility_columns * inertia.col(0);
    if (intrinsic->estimator) {
      intrinsic->estimator->sample(o.momentum_row, dq, dt, force_angle);
      force_angle = intrinsic->estimator->bar_theta;
    }
    const auto& command = intrinsic->reference;
    const Eigen::Vector2d tangent(std::cos(force_angle), std::sin(force_angle));
    o.pd = intrinsic->anchor + tangent*command.travel;
    o.vd = tangent*command.velocity;
    o.bd = command.acceleration + motion.kv*command.velocity + motion.kp*command.travel;
    o.u.head<2>() = startup*(tangent*o.bd - motion.kv*Eigen::Vector2d(o.v.x(),o.v.z()) -
        motion.kp*(Eigen::Vector2d(o.p.x(),o.p.z())-intrinsic->anchor));
    const double coupling = tangent.dot(inertia*Eigen::Vector2d(-tangent.y(), tangent.x()));
    const double mass = tangent.dot(inertia*tangent);
    const double ratio = coupling/mass;
    o.tangent_gain = fd/mass + ratio*o.bd;
    o.force_slope = fd*ratio - o.bd*inertia.determinant()/mass;
  }
  const double active_force = startup*(fd + force_correction);
  o.force_command = (1-startup)*initial_force + active_force;
  if (estimator) {
    o.tangent_basis = mapping.solve(V7::Unit(0));
    estimator->sample(o.mass * o.tangent_basis, dq, dt, initial_angle);
    force_angle = estimator->bar_theta;
  }
  o.force_input = {active_force*std::sin(force_angle),
                  -o.force_command+active_force*(1-std::cos(force_angle))};
  o.raw = o.coriolis + o.mass*mapping.solve(o.u-bias) +
          j.row(0).transpose()*o.force_input.x() + j.row(2).transpose()*o.force_input.y();
  if (!o.raw.allFinite()) throw std::runtime_error("Nonfinite command");
  return o;
}
}  // namespace fr3_hmfc
