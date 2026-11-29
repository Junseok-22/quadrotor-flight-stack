#include <Eigen/Geometry>
#include <gtest/gtest.h>

TEST(Hello, QuaternionRotatesXToY) {
  Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()));
  EXPECT_TRUE((q * Eigen::Vector3d::UnitX()).isApprox(Eigen::Vector3d::UnitY(), 1e-12));
}
