#include <gtest/gtest.h>

#include <cmath>

#include "qsim/quadrotor.hpp"

using namespace qsim;

namespace {

QuadState run(const Quadrotor& quad, QuadState s, const Vec4& cmd, double t_end,
              const Environment& env = {}, double dt = 1e-3) {
  const int n = static_cast<int>(std::lround(t_end / dt));
  for (int i = 0; i < n; ++i) s = quad.step(s, cmd, dt, env);
  return s;
}

QuadState hovering(const Quadrotor& quad) {
  QuadState s;
  s.rotor_speed.setConstant(quad.hover_rotor_speed());
  return s;
}

}  // namespace

TEST(Quadrotor, HoverThrustEqualsWeight) {
  const Quadrotor quad;
  const Wrench u = quad.wrench(State{}, Vec4::Constant(quad.hover_rotor_speed()), {});
  const auto& b = quad.params().body;
  EXPECT_NEAR(u.force_body.z(), b.mass * b.gravity, 1e-9);
  EXPECT_LT(u.torque_body.norm(), 1e-12);  // balanced: no roll/pitch/yaw torque
}

TEST(Quadrotor, HoverAtComputedThrustHoldsAltitude) {
  const Quadrotor quad;
  const Vec4 cmd = Vec4::Constant(quad.hover_rotor_speed());
  const QuadState s0 = hovering(quad);
  const QuadState s = run(quad, s0, cmd, 10.0);
  EXPECT_LT(s.body.p.norm(), 1e-9);
  EXPECT_LT(s.body.v.norm(), 1e-9);
  EXPECT_LT(quat::angle_between(s.body.q, s0.body.q), 1e-12);
}

TEST(Quadrotor, MotorLagIsFirstOrder) {
  const Quadrotor quad;
  const double tau = quad.params().motor_tau;
  const double target = 800.0;
  const QuadState s = run(quad, QuadState{}, Vec4::Constant(target), tau);
  // After one time constant, a first-order lag reaches 1 - e^-1 = 63.2% of the step.
  EXPECT_NEAR(s.rotor_speed(0), target * (1.0 - std::exp(-1.0)), 1e-7 * target);
}

TEST(Quadrotor, RotorCommandsAreClamped) {
  const Quadrotor quad;
  const QuadState s = run(quad, QuadState{}, Vec4(5000, -100, 5000, -100), 1.0);
  EXPECT_NEAR(s.rotor_speed(0), quad.params().rotor_speed_max, 1e-3);
  EXPECT_NEAR(s.rotor_speed(1), 0.0, 1e-9);
}

TEST(Quadrotor, MixerInvertsAllocation) {
  const Quadrotor quad;
  const Vec4 desired(12.0, 0.05, -0.08, 0.01);  // feasible thrust/torque
  const Vec4 w = quad.mix(desired);
  const Vec4 f = quad.params().k_thrust * w.array().square();
  EXPECT_LT((quad.allocation() * f - desired).norm(), 1e-9);
}

TEST(Quadrotor, MixerSaturatesInfeasibleRequest) {
  const Quadrotor quad;
  const Vec4 w = quad.mix(Vec4(1000.0, 0, 0, 0));
  EXPECT_TRUE(w.isApprox(Vec4::Constant(quad.params().rotor_speed_max)));
  EXPECT_TRUE(quad.mix(Vec4(-5.0, 0, 0, 0)).isZero());
}

TEST(Quadrotor, TorqueSigns) {
  // Each axis request should accelerate only that axis, in the requested direction.
  const Quadrotor quad;
  const auto& b = quad.params().body;
  for (int axis = 0; axis < 3; ++axis) {
    Vec4 cmd(b.mass * b.gravity, 0, 0, 0);
    cmd(1 + axis) = 0.02;
    QuadState s = hovering(quad);
    s.rotor_speed = quad.mix(cmd);
    const Vec4 cmd_w = s.rotor_speed;
    s = run(quad, s, cmd_w, 0.05);
    EXPECT_GT(s.body.w(axis), 0.0) << "axis " << axis;
    for (int other = 0; other < 3; ++other) {
      if (other != axis) {
        EXPECT_NEAR(s.body.w(other), 0.0, 1e-9) << "axis " << axis;
      }
    }
  }
}

TEST(Quadrotor, SpeedingUpCcwRotorsYawsClockwise) {
  // Rotors 1 and 3 spin CCW; their reaction torque yaws the airframe CW (negative z).
  const Quadrotor quad;
  QuadState s = hovering(quad);
  Vec4 cmd = s.rotor_speed;
  cmd(1) += 20.0;
  cmd(3) += 20.0;
  cmd(0) -= 20.0;
  cmd(2) -= 20.0;
  s = run(quad, s, cmd, 0.2);
  EXPECT_LT(s.body.w.z(), 0.0);
  EXPECT_NEAR(s.body.w.x(), 0.0, 1e-9);
  EXPECT_NEAR(s.body.w.y(), 0.0, 1e-9);
}

TEST(Quadrotor, DragDampsHorizontalVelocity) {
  const Quadrotor quad;
  QuadState s = hovering(quad);
  s.body.v = Vec3(5.0, 0, 0);
  const Vec4 cmd = s.rotor_speed;
  const QuadState s1 = run(quad, s, cmd, 1.0);
  const QuadState s2 = run(quad, s1, cmd, 1.0);
  EXPECT_LT(s1.body.v.x(), 5.0);
  EXPECT_LT(s2.body.v.x(), s1.body.v.x());
  EXPECT_GT(s2.body.v.x(), 0.0);
}

TEST(Quadrotor, SteadyWindCarriesQuadToWindSpeed) {
  const Quadrotor quad;
  Environment env;
  env.wind_world = Vec3(3.0, -1.0, 0);
  const QuadState s0 = hovering(quad);
  const QuadState s = run(quad, s0, s0.rotor_speed, 40.0, env);
  EXPECT_LT((s.body.v - env.wind_world).norm(), 0.01);
  EXPECT_LT(std::abs(s.body.p.z()), 1e-9);  // horizontal wind, level attitude: no altitude change
}
