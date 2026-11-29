#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>

#include "qsim/rk4.hpp"

namespace {

// Harmonic oscillator x'' = -x, exact solution x = cos t, v = -sin t.
double oscillator_error(double h, double t_end) {
  auto f = [](double, const Eigen::Vector2d& x) { return Eigen::Vector2d(x(1), -x(0)); };
  Eigen::Vector2d x(1.0, 0.0);
  const int n = static_cast<int>(std::lround(t_end / h));
  for (int i = 0; i < n; ++i) x = qsim::rk4_step(x, i * h, h, f);
  return (x - Eigen::Vector2d(std::cos(t_end), -std::sin(t_end))).norm();
}

}  // namespace

TEST(Rk4, ExactForCubicPolynomial) {
  // x' = 3t^2 + 2t + 1 -> RK4 integrates polynomials up to degree 3 in t exactly.
  auto f = [](double t, const double&) { return 3 * t * t + 2 * t + 1; };
  double x = 0.0;
  const double h = 0.25;
  for (int i = 0; i < 8; ++i) x = qsim::rk4_step(x, i * h, h, f);
  EXPECT_NEAR(x, 8.0 + 4.0 + 2.0, 1e-12);  // t^3 + t^2 + t at t = 2
}

TEST(Rk4, FourthOrderConvergence) {
  const double e1 = oscillator_error(0.1, 10.0);
  const double e2 = oscillator_error(0.05, 10.0);
  const double order = std::log2(e1 / e2);
  EXPECT_NEAR(order, 4.0, 0.1) << "e1=" << e1 << " e2=" << e2;
}
