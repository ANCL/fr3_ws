#pragma once
#include <Eigen/Core>
#include <cmath>

namespace fr3_hmfc {
class Iac1Estimator {
 public:
  using JointVector = Eigen::Matrix<double, 7, 1>;
  static constexpr double gamma = 0.2;
  static constexpr double initial_angle = -0.3490658503988659;

  explicit Iac1Estimator(double gain = gamma) : gain_(gain) {}

  void sample(const JointVector& row, const JointVector& dq, double dt,
              double initial = initial_angle) {
    beta = -gain_ * row.dot(dq);
    if (dt == 0) {
      hat_theta = initial - beta;
    } else {
      // Integrate the model-only change in the momentum row at held velocity.
      hat_theta += gain_ * ((row - previous_row_).dot(previous_dq_) + dt * previous_drift_);
    }
    bar_theta = hat_theta + beta;
    previous_row_ = row;
    previous_dq_ = dq;
  }

  void set_drift(double commanded_momentum_rate, double force) {
    previous_drift_ = commanded_momentum_rate - std::sin(bar_theta) * force;
  }

  double hat_theta = 0, beta = 0, bar_theta = 0;

 private:
  double gain_;
  JointVector previous_row_ = JointVector::Zero(), previous_dq_ = JointVector::Zero();
  double previous_drift_ = 0;
};
}  // namespace fr3_hmfc
