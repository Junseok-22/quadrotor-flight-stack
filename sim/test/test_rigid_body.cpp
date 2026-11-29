#include <gtest/gtest.h>

#include <algorithm>
#include <numbers>

#include "qsim/rigid_body.hpp"

using namespace qsim;
using std::numbers::pi;

namespace {

State simulate(const RigidBody& body, State s, const Wrench& u, double dt, double t_end) {
  const int n = static_cast<int>(std::lround(t_end / dt));
  for (int i = 0; i < n; ++i) s = body.step(s, u, dt);
  return s;
}

}  // namespace

TEST(RigidBody, PackUnpackRoundTrip) {
  State s;
  s.p = Vec3(1, 2, 3);
  s.v = Vec3(-1, 0.5, 2);
  s.q = quat::exp(Vec3(0.1, 0.2, 0.3));
  s.w = Vec3(4, 5, 6);
  const State r = State::unpack(s.pack());
  EXPECT_EQ(r.p, s.p);
  EXPECT_EQ(r.v, s.v);
  EXPECT_EQ(r.q.coeffs(), s.q.coeffs());
  EXPECT_EQ(r.w, s.w);
}

TEST(RigidBody, FreeFall) {
  const RigidBody body;
  State s0;
  s0.p = Vec3(1.0, -2.0, 100.0);
  s0.v = Vec3(3.0, 0.5, 4.0);
  s0.q = quat::exp(Vec3(0.2, -0.1, 0.4));
  const double t = 2.0;
  const State s = simulate(body, s0, {}, 1e-3, t);

  const Vec3 g(0, 0, -body.params().gravity);
  EXPECT_LT((s.p - (s0.p + s0.v * t + 0.5 * g * t * t)).norm(), 1e-9);
  EXPECT_LT((s.v - (s0.v + g * t)).norm(), 1e-9);
  EXPECT_LT(quat::angle_between(s.q, s0.q), 1e-12);  // no torque, no spin -> attitude fixed
}

TEST(RigidBody, HoverThrustHoldsPosition) {
  const RigidBody body;
  Wrench u;
  u.force_body = Vec3(0, 0, body.params().mass * body.params().gravity);
  const State s = simulate(body, State{}, u, 1e-3, 5.0);
  EXPECT_LT(s.p.norm(), 1e-9);
  EXPECT_LT(s.v.norm(), 1e-9);
}

TEST(RigidBody, BodyForceIsRotatedIntoWorld) {
  // Rolled +90 deg about x: body +z (thrust) points along world -y.
  const RigidBody body;
  State s0;
  s0.q = quat::exp(Vec3(pi / 2, 0, 0));
  Wrench u;
  u.force_body = Vec3(0, 0, 2.0 * body.params().mass);  // 2 m/s^2 along body z
  u.force_world = Vec3(0, 0, body.params().mass * body.params().gravity);  // cancel gravity
  const State s = simulate(body, s0, u, 1e-3, 1.0);
  EXPECT_LT((s.v - Vec3(0, -2.0, 0)).norm(), 1e-9);
}

TEST(RigidBody, ConstantSpinAboutPrincipalAxis) {
  // Torque-free spin about a principal axis: omega stays constant,
  // attitude follows q(t) = q0 ⊗ exp(omega t).
  const RigidBody body;  // diag(0.01, 0.01, 0.02)
  State s0;
  s0.q = quat::exp(Vec3(0.3, -0.5, 0.1));
  s0.w = Vec3(0, 0, 10.0);  // ~1.6 rev/s
  const double t = 10.0;
  const State s = simulate(body, s0, {}, 1e-3, t);

  EXPECT_LT((s.w - s0.w).norm(), 1e-12);
  EXPECT_LT(quat::angle_between(s.q, s0.q * quat::exp(s0.w * t)), 1e-9);
  EXPECT_NEAR(s.q.norm(), 1.0, 1e-15);
}

TEST(RigidBody, ConstantSpinSphericalBodyAnyAxis) {
  RigidBodyParams params;
  params.inertia = Mat3::Identity() * 0.02;
  const RigidBody body(params);
  State s0;
  s0.w = Vec3(3.0, -4.0, 2.0);
  const double t = 5.0;
  const State s = simulate(body, s0, {}, 1e-3, t);
  EXPECT_LT((s.w - s0.w).norm(), 1e-12);
  EXPECT_LT(quat::angle_between(s.q, quat::exp(s0.w * t)), 1e-9);
}

TEST(RigidBody, TorqueFreeTumbleConservesEnergyAndMomentum) {
  // Asymmetric body spinning near the unstable intermediate axis: omega varies a lot,
  // but kinetic energy and world-frame angular momentum must be conserved.
  RigidBodyParams params;
  params.inertia = Vec3(0.01, 0.015, 0.02).asDiagonal();
  params.gravity = 0.0;  // isolate rotation; gravity would add translational energy
  const RigidBody body(params);
  State s0;
  s0.w = Vec3(0.05, 8.0, 0.05);
  const double E0 = body.kinetic_energy(s0);
  const Vec3 L0 = body.angular_momentum_world(s0);

  State s = s0;
  double max_dw = 0.0;
  for (int i = 0; i < 10000; ++i) {  // 10 s at 1 kHz
    s = body.step(s, {}, 1e-3);
    max_dw = std::max(max_dw, (s.w - s0.w).norm());
  }
  EXPECT_GT(max_dw, 8.0);  // it actually flipped (Dzhanibekov effect)
  EXPECT_LT(std::abs(body.kinetic_energy(s) - E0) / E0, 1e-9);
  EXPECT_LT((body.angular_momentum_world(s) - L0).norm() / L0.norm(), 1e-9);
}
