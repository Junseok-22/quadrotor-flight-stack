#include <Eigen/Geometry>
#include <iostream>

int main() {
  // Rotate body x-axis 90 deg about z: expect world y-axis.
  Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()));
  Eigen::Vector3d v = q * Eigen::Vector3d::UnitX();
  std::cout << "hello sim: Eigen " << EIGEN_WORLD_VERSION << '.' << EIGEN_MAJOR_VERSION << '.'
            << EIGEN_MINOR_VERSION << ", q*x = " << v.transpose() << '\n';
  return 0;
}
