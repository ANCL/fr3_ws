#include "fic1_planar_reference.hpp"
#include <iostream>
#include <sstream>

int main(int argc, char** argv) {
  try {
    if (argc != 3) throw std::runtime_error("Usage: fic1_model_check model.urdf checks.csv");
    fr3_hmfc::Fic1Model model(argv[1]);
    std::ifstream input(argv[2]);
    if (!input) throw std::runtime_error("Cannot read MATLAB checks");
    std::string line; int count = 0; double worst = 0;
    while (std::getline(input, line)) {
      std::replace(line.begin(), line.end(), ',', ' ');
      std::istringstream row(line); std::array<double, 21> a{};
      for (auto& v : a) if (!(row >> v)) throw std::runtime_error("Malformed check row");
      const auto out = model.evaluate({a[1], a[2]}, {a[3], a[4]}, a[0]);
      Eigen::Matrix<double, 16, 1> actual, expected;
      actual << Eigen::Map<const Eigen::Vector4d>(out.jacobian.data()),
                Eigen::Map<const Eigen::Vector4d>(out.mass.data()),
                out.gravity, out.coriolis, out.jdotdq, out.tau;
      for (int i=0; i<16; ++i) expected[i] = a[i+5];
      worst = std::max(worst, (actual - expected).cwiseAbs().maxCoeff());
      if (worst > 1e-8) {
        std::cerr << "actual: " << actual.transpose() << "\nexpected: " << expected.transpose() << '\n';
        std::cerr << "p: " << out.p.transpose() << "; up: " << out.up.transpose() << '\n';
        throw std::runtime_error("MATLAB/libfranka mismatch: " + std::to_string(worst));
      }
      ++count;
    }
    if (count != 181) throw std::runtime_error("Expected 181 model checks");
    std::cout << count << " MATLAB/libfranka checks passed; max absolute difference " << worst << '\n';
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
