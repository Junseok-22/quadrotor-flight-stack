#include <gtest/gtest.h>

#include <numbers>

#include "qsim/quat.hpp"

using namespace qsim::quat;
using std::numbers::pi;

TEST(Quat, ExpOfZAxisRotatesXToY) {
  const Quat q = exp(Vec3(0, 0, pi / 2));
  EXPECT_TRUE((q * Vec3::UnitX()).isApprox(Vec3::UnitY(), 1e-12));
}

TEST(Quat, ExpLogRoundTrip) {
  for (const Vec3& r : {Vec3(0.3, -1.2, 0.7), Vec3(1e-9, 0, -2e-9), Vec3(0, 3.0, 0), Vec3::Zero().eval()}) {
    const Quat q = exp(r);
    EXPECT_NEAR(q.norm(), 1.0, 1e-15);
    EXPECT_LT((log(q) - r).norm(), 1e-12);
  }
}

TEST(Quat, LogPicksShortestRotation) {
  const Quat q = exp(Vec3(0, 0, 0.5));
  Quat neg = q;
  neg.coeffs() = -q.coeffs();
  EXPECT_LT((log(neg) - Vec3(0, 0, 0.5)).norm(), 1e-12);
}

TEST(Quat, ExpMatchesEigenAngleAxis) {
  const Vec3 axis = Vec3(1, 2, -3).normalized();
  const Quat ref(Eigen::AngleAxisd(1.1, axis));
  EXPECT_LT(angle_between(exp(1.1 * axis), ref), 1e-12);
}

TEST(Quat, DerivativeMatchesFiniteDifference) {
  const Quat q = exp(Vec3(0.4, -0.2, 1.0));
  const Vec3 w(0.7, -1.3, 2.1);
  const double h = 1e-6;
  // For constant body rate, q(t+h) = q ⊗ exp(w h).
  const Quat q_next = q * exp(w * h);
  const Eigen::Vector4d fd = (q_next.coeffs() - q.coeffs()) / h;
  EXPECT_LT((derivative(q, w).coeffs() - fd).norm(), 1e-5);
}
