#pragma once
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <Eigen/Dense>
#include <franka/model.h>
#include <franka/robot_state.h>

namespace fr3_hmfc {
using V2 = Eigen::Vector2d;
using M2 = Eigen::Matrix2d;

inline std::string read_file(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot open " + path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

struct Fic1Output {
  V2 p, v, pd, vd, up, force, tau, gravity, coriolis, jdotdq;
  M2 mass, jacobian;
};

class Fic1Model {
 public:
  explicit Fic1Model(const std::string& urdf) : model_(read_file(urdf)) {}

  Fic1Output evaluate(const V2& q, const V2& dq, double t) const {
    if (!q.allFinite() || !dq.allFinite() || !std::isfinite(t))
      throw std::runtime_error("Nonfinite FIC1 state or time");
    franka::RobotState state{};
    state.q = {0, q[0], 0, q[1], 0, M_PI / 2, 0};
    state.dq = {0, dq[0], 0, dq[1], 0, 0, 0};
    state.O_ddP_O = {0, 0, -9.81};
    state.F_T_EE = state.F_T_NE = state.NE_T_EE = state.EE_T_K =
        {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const auto ma = model_.mass(state);
    const auto ca = model_.coriolis(state);
    const auto ga = model_.gravity(state);
    const auto ja = model_.zeroJacobian(franka::Frame::kEndEffector, state);
    const auto pa = model_.pose(franka::Frame::kEndEffector, state);
    const auto ea = model_.pose(franka::Frame::kJoint4, state);
    Eigen::Map<const Eigen::Matrix<double, 7, 7>> M(ma.data());
    Eigen::Map<const Eigen::Matrix<double, 6, 7>> J(ja.data());
    const Eigen::Vector3d p(pa[12], pa[13], pa[14]);
    const Eigen::Vector3d elbow(ea[12], ea[13], ea[14]);
    const Eigen::Vector3d shoulder(0, 0, 0.333);
    const Eigen::Vector3d velocity = J.block<3, 1>(0, 1) * dq[0] + J.block<3, 1>(0, 3) * dq[1];
    const Eigen::Vector3d a2 = J.block<3, 1>(3, 1), a4 = J.block<3, 1>(3, 3);
    const Eigen::Vector3d elbow_velocity = a2.cross(elbow - shoulder) * dq[0];
    const Eigen::Vector3d jd = a2.cross(velocity) * dq[0] +
        a4.cross(velocity - elbow_velocity) * dq[1];
    Fic1Output out;
    out.p = {p.x(), p.z()}; out.v = {velocity.x(), velocity.z()};
    out.jdotdq = {jd.x(), jd.z()};
    for (int i = 0; i < 2; ++i) {
      const int ii = i == 0 ? 1 : 3;
      out.gravity[i] = ga[ii]; out.coriolis[i] = ca[ii];
      for (int j = 0; j < 2; ++j) {
        out.mass(i, j) = M(ii, j == 0 ? 1 : 3);
        out.jacobian(i, j) = J(i == 0 ? 0 : 2, j == 0 ? 1 : 3);
      }
    }
    if (std::abs(out.jacobian.determinant()) < 1e-5)
      throw std::runtime_error("FIC1 planar Jacobian is singular");
    const double s = std::clamp(t / 36.0, 0.0, 1.0);
    out.pd = {0.55 + 0.20 * s*s*s * (10 + s * (-15 + 6*s)), 0.20};
    out.vd = {30 * 0.20 / 36 * s*s * (1-s)*(1-s), 0};
    const V2 ad(60 * 0.20 / (36*36) * s*(1-s)*(1-2*s), 0);
    out.up = ad + 22 * (out.vd - out.v) + 25 * (out.pd - out.p);
    const M2 K = out.jacobian.inverse();
    const M2 lambda = K.transpose() * out.mass * K;
    out.force = K.transpose() * (out.coriolis + out.gravity) +
        lambda * (out.up - out.jdotdq) - V2(0, 10);
    out.tau = out.jacobian.transpose() * out.force;
    if (!out.tau.allFinite() || out.tau.cwiseAbs().maxCoeff() > 87)
      throw std::runtime_error("Nonfinite or out-of-limit FIC1 torque");
    return out;
  }

 private:
  franka::Model model_;
};
}  // namespace fr3_hmfc
