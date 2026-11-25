#pragma once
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
inline double smooth(double t) {
  const double s = std::clamp(t, 0.0, 1.0);
  return s*s*s*(10+s*(-15+6*s));
}
struct SevenOutput {
  V7 raw, gravity, u;
  V7 tangent_basis = V7::Zero();
  V7 coriolis;
  Eigen::Vector3d p, v;
  Eigen::Vector2d pd, vd, force_input;
  M7 mass, a;
  double sigma, force_command;
  double pitch = 0, pitch_velocity = 0;
};
inline SevenOutput seven_control(const franka_hardware::Model& model,
    const franka::RobotState& state, const V7& hold, double t, double fd = 10,
    double initial_force = 0, double normal_position = 0.2,
    Iac1Estimator* estimator = nullptr, double dt = 0, bool fic2a3 = false,
    double force_correction = 0, double initial_angle = Iac1Estimator::initial_angle,
    double force_angle = 0, bool stationary_reference = false) {
  const V7 q = Eigen::Map<const V7>(state.q.data());
  const V7 dq = Eigen::Map<const V7>(state.dq.data());
  if (!q.allFinite() || !dq.allFinite() || !std::isfinite(t))
    throw std::runtime_error("Nonfinite seven-axis state");
  SevenOutput o;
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
  const double s = stationary_reference ? 0 : std::clamp(t/36.0, 0.0, 1.0);
  const double travel = 0.20*s*s*s*(10+s*(-15+6*s));
  o.pd = {fic2a3 ? fic2a3_surface_origin_x + (0.10 + travel) :
          (stationary_reference ? 0.45 : 0.55) + travel, normal_position};
  o.vd = {30*0.20/36*s*s*(1-s)*(1-s), 0};
  const Eigen::Vector2d ad(60*0.20/(36*36)*s*(1-s)*(1-2*s), 0);
  const double startup = smooth(t);
  o.u.head<2>() = startup*(ad+22*(o.vd-Eigen::Vector2d(o.v.x(),o.v.z()))+
                                         25*(o.pd-Eigen::Vector2d(o.p.x(),o.p.z())));
  for (int k=0; k<5; ++k) o.u[k+2] = 100*(hold[held[k]]-q[held[k]])-20*dq[held[k]];
  V7 bias = V7::Zero(); bias[0]=jd.x(); bias[1]=jd.z();
  if (fic2a3) {
    const auto pitch = fic2a3_pitch(Eigen::Map<const Eigen::Vector3d>(pa.data()+8), omega, angular_bias);
    o.pitch = pitch.position;
    o.pitch_velocity = pitch.velocity;
    o.a.row(fic2a3_pitch_row) = pitch.angular_gradient.transpose() * j.bottomRows<3>();
    bias[fic2a3_pitch_row] = pitch.bias;
    const double error = fic2a3_pitch_reference - pitch.position;
    o.u[fic2a3_pitch_row] = startup * (25 * error - 22 * pitch.velocity);
  }
  const Eigen::JacobiSVD<M7> svd(o.a);
  o.sigma = svd.singularValues()[6];
  if (o.sigma < 0.02) throw std::runtime_error("Seven-axis task mapping near singularity");
  const auto mapping = o.a.partialPivLu();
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
  if (!o.raw.allFinite()) throw std::runtime_error("Nonfinite seven-axis command");
  return o;
}
}  // namespace fr3_hmfc
