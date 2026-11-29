// Unit tests: rotation helpers, cascaded position controller, geometric controller.
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "qr_geom.h"
#include "qr_math.h"
#include "qr_pos.h"

namespace {

constexpr float kG = 9.80665f;

void quat_from_axis_angle(float ax, float ay, float az, float angle, float q[4]) {
  const float n = std::sqrt(ax * ax + ay * ay + az * az), s = std::sin(0.5f * angle) / n;
  q[0] = std::cos(0.5f * angle);
  q[1] = ax * s;
  q[2] = ay * s;
  q[3] = az * s;
}

qr_ref_t hover_ref() {
  qr_ref_t r{};
  return r;
}

}  // namespace

// ---------------- rotation helpers ----------------
TEST(Math, QuatRotRoundTrip) {
  const float axes[][4] = {{1, 0, 0, 0.3f}, {0, 1, 0, -2.5f}, {0, 0, 1, 3.1f}, {1, -2, 0.5f, 1.7f},
                           {-0.3f, 0.2f, 1, 3.0f}, {1, 1, 1, 0.0f}};
  for (const auto& a : axes) {
    float q[4], R[9], q2[4];
    quat_from_axis_angle(a[0], a[1], a[2], a[3], q);
    if (q[0] < 0) for (float& x : q) x = -x;
    qr_quat_to_rot(q, R);
    qr_rot_to_quat(R, q2);
    for (int i = 0; i < 4; ++i) EXPECT_NEAR(q2[i], q[i], 2e-6f) << a[3];
  }
}

TEST(Math, RotFromB3YawLevel) {
  const float b3[3] = {0, 0, 1};
  float R[9];
  ASSERT_TRUE(qr_rot_from_b3_yaw(b3, 0.0f, R));
  for (int i = 0; i < 9; ++i) EXPECT_NEAR(R[i], (i % 4 == 0) ? 1.0f : 0.0f, 1e-7f);
  ASSERT_TRUE(qr_rot_from_b3_yaw(b3, std::numbers::pi_v<float> / 2, R));
  EXPECT_NEAR(R[3], 1.0f, 1e-6f);  // body x points north (+y world)
}

TEST(Math, ForceLimitKeepsAltitudePriority) {
  float F[3] = {20.0f, 0.0f, 9.8f};
  EXPECT_TRUE(qr_force_limit(F, 0.7853982f, 1.0f, 100.0f));  // 45 deg
  EXPECT_NEAR(F[2], 9.8f, 1e-6f);
  EXPECT_NEAR(F[0], 9.8f, 1e-4f);  // tan(45) * Fz
  float G[3] = {0.0f, 0.0f, -5.0f};
  EXPECT_TRUE(qr_force_limit(G, 0.7853982f, 1.0f, 100.0f));
  EXPECT_FLOAT_EQ(G[2], 1.0f);
  float H[3] = {1.0f, 0.0f, 9.8f};
  EXPECT_FALSE(qr_force_limit(H, 0.7853982f, 1.0f, 100.0f));
}

TEST(Math, ThrustAlongBodyZ) {
  const float F[3] = {0.0f, 0.0f, 10.0f};
  float q[4];
  quat_from_axis_angle(1, 0, 0, std::numbers::pi_v<float> / 3, q);  // 60 deg roll
  EXPECT_NEAR(qr_thrust_along_body_z(F, q), 5.0f, 1e-5f);
}

// ---------------- cascaded position ----------------
TEST(Pos, HoverOnReferenceGivesWeightAndLevel) {
  qr_pos_config_t cfg;
  qr_pos_config_default(&cfg);
  qr_pos_t c;
  qr_pos_init(&c, &cfg);
  const qr_ref_t r = hover_ref();
  const float p[3] = {0, 0, 0}, v[3] = {0, 0, 0};
  float F[3], q[4];
  qr_pos_update(&c, &r, p, v, F, q);
  EXPECT_NEAR(F[2], cfg.mass * kG, 1e-5f);
  EXPECT_NEAR(F[0], 0.0f, 1e-7f);
  EXPECT_NEAR(q[0], 1.0f, 1e-7f);
}

TEST(Pos, TargetAheadPitchesForward) {
  // To accelerate toward +x the body z axis tilts toward +x: positive rotation about +y.
  qr_pos_config_t cfg;
  qr_pos_config_default(&cfg);
  qr_pos_t c;
  qr_pos_init(&c, &cfg);
  qr_ref_t r = hover_ref();
  r.p[0] = 1.0f;
  const float p[3] = {0, 0, 0}, v[3] = {0, 0, 0};
  float F[3], q[4];
  qr_pos_update(&c, &r, p, v, F, q);
  // P path plus the integrator's first trapezoidal step (e_prev primed with e).
  EXPECT_NEAR(F[0], cfg.mass * (cfg.kp_vel[0] * cfg.kp_pos[0] + cfg.ki_vel[0] * cfg.dt * 1.0f), 1e-5f);
  EXPECT_GT(q[2], 0.0f);
  EXPECT_NEAR(q[1], 0.0f, 1e-7f);
}

TEST(Pos, AccelerationFeedForwardPassesThrough) {
  qr_pos_config_t cfg;
  qr_pos_config_default(&cfg);
  qr_pos_t c;
  qr_pos_init(&c, &cfg);
  qr_ref_t r = hover_ref();
  r.a[1] = 2.0f;
  const float p[3] = {0, 0, 0}, v[3] = {0, 0, 0};
  float F[3], q[4];
  qr_pos_update(&c, &r, p, v, F, q);
  EXPECT_NEAR(F[1], 2.0f * cfg.mass, 1e-5f);
}

TEST(Pos, IntegratorHeldWhileTiltLimited) {
  qr_pos_config_t cfg;
  qr_pos_config_default(&cfg);
  qr_pos_t c;
  qr_pos_init(&c, &cfg);
  qr_ref_t r = hover_ref();
  r.p[0] = 100.0f;  // far away: velocity and tilt limits engage
  const float p[3] = {0, 0, 0}, v[3] = {0, 0, 0};
  float F[3], q[4];
  for (int i = 0; i < 500; ++i) qr_pos_update(&c, &r, p, v, F, q);
  EXPECT_TRUE(c.saturated);
  EXPECT_LT(std::fabs(c.integ[0]), 0.2f);  // only the first step integrated
}

// ---------------- geometric ----------------
class Geom : public ::testing::Test {
 protected:
  void SetUp() override {
    qr_geom_config_default(&cfg);
    cfg.gyro_lpf_hz = 0.0f;  // isolate the control law
    qr_geom_init(&c, &cfg);
  }
  qr_geom_config_t cfg;
  qr_geom_t c;
};

TEST_F(Geom, TranslationalGainsMatchCascaded) {
  qr_pos_config_t pc;
  qr_pos_config_default(&pc);
  EXPECT_FLOAT_EQ(cfg.kx[0], pc.mass * pc.kp_vel[0] * pc.kp_pos[0]);
  EXPECT_FLOAT_EQ(cfg.kv[2], pc.mass * pc.kp_vel[2]);
  EXPECT_FLOAT_EQ(cfg.ki[1], pc.mass * pc.ki_vel[1]);
}

TEST_F(Geom, ForceMatchesCascadedForAnyState) {
  // Same reference and state sequence -> identical desired force from both controllers.
  qr_pos_config_t pc;
  qr_pos_config_default(&pc);
  qr_pos_t pos;
  qr_pos_init(&pos, &pc);
  qr_ref_t r{};
  r.p[0] = 2.0f;   // start 2 m off the reference: integrator forms must still agree
  r.v[1] = 0.5f;
  r.a[2] = 0.3f;
  for (int k = 0; k < 50; ++k) {
    const float p[3] = {0.02f * k, -0.01f * k, 0.005f * k}, v[3] = {0.5f, -0.2f, 0.1f};
    float F[3], q[4];
    qr_pos_update(&pos, &r, p, v, F, q);
    qr_geom_position_step(&c, &r, p, v);
    for (int i = 0; i < 3; ++i) ASSERT_NEAR(c.force_sp[i], F[i], 1e-4f) << "step " << k << " axis " << i;
  }
}

TEST_F(Geom, ForceMatchesCascadedWhenSaturated) {
  // 20 m / 8 m off: velocity setpoint and force limits are active in both controllers.
  qr_pos_config_t pc;
  qr_pos_config_default(&pc);
  qr_pos_t pos;
  qr_pos_init(&pos, &pc);
  qr_ref_t r{};
  r.p[0] = 20.0f;
  r.p[2] = -8.0f;
  for (int k = 0; k < 50; ++k) {
    const float p[3] = {0.1f * k, 0.0f, -0.05f * k}, v[3] = {0.3f * k, 0.0f, -0.1f * k};
    float F[3], q[4];
    qr_pos_update(&pos, &r, p, v, F, q);
    qr_geom_position_step(&c, &r, p, v);
    for (int i = 0; i < 3; ++i) ASSERT_NEAR(c.force_sp[i], F[i], 1e-4f) << "step " << k << " axis " << i;
  }
  EXPECT_TRUE(pos.saturated);
}

TEST(VelLimit, ScalesWholeVectorToKeepDirection) {
  float v[3] = {8.0f, 6.0f, -6.0f};  // |xy| = 10 > 6, |z| = 6 > 3: z binds (scale 0.5)
  EXPECT_TRUE(qr_vel_limit(v, 6.0f, 3.0f));
  EXPECT_FLOAT_EQ(v[0], 4.0f);
  EXPECT_FLOAT_EQ(v[1], 3.0f);
  EXPECT_FLOAT_EQ(v[2], -3.0f);
  float u[3] = {3.0f, 0.0f, 1.0f};
  EXPECT_FALSE(qr_vel_limit(u, 6.0f, 3.0f));
  EXPECT_FLOAT_EQ(u[0], 3.0f);
}

TEST_F(Geom, ZeroErrorGivesZeroTorqueAndWeight) {
  const qr_ref_t r = hover_ref();
  const float p[3] = {0, 0, 0}, v[3] = {0, 0, 0}, q[4] = {1, 0, 0, 0}, w[3] = {0, 0, 0};
  float rotor[4];
  qr_geom_position_step(&c, &r, p, v);
  qr_geom_attitude_step(&c, &r, q, w, rotor);
  for (float t : c.torque) EXPECT_NEAR(t, 0.0f, 1e-7f);
  EXPECT_NEAR(c.thrust, cfg.mass * kG, 1e-5f);
}

TEST_F(Geom, RolledRightGivesRestoringTorque) {
  const qr_ref_t r = hover_ref();
  const float p[3] = {0, 0, 0}, v[3] = {0, 0, 0}, w[3] = {0, 0, 0};
  float q[4], rotor[4];
  quat_from_axis_angle(1, 0, 0, 0.1f, q);
  qr_geom_position_step(&c, &r, p, v);
  qr_geom_attitude_step(&c, &r, q, w, rotor);
  EXPECT_NEAR(c.torque[0], -cfg.kR[0] * std::sin(0.1f), 1e-5f);  // e_R = sin(angle) * axis
  EXPECT_NEAR(c.torque[1], 0.0f, 1e-7f);
}

TEST_F(Geom, RateFeedForwardWhenTrackingPerfectly) {
  // On the desired attitude and rate, the torque is the feed-forward J W_d_dot + W x J W.
  qr_ref_t r = hover_ref();
  r.omega[0] = 0.5f;
  r.omega[2] = -0.2f;
  r.omega_dot[1] = 3.0f;
  const float p[3] = {0, 0, 0}, v[3] = {0, 0, 0}, q[4] = {1, 0, 0, 0};
  float rotor[4];
  qr_geom_position_step(&c, &r, p, v);
  qr_geom_attitude_step(&c, &r, q, r.omega, rotor);
  const float J[3] = {cfg.inertia[0], cfg.inertia[1], cfg.inertia[2]};
  const float* W = r.omega;
  const float gyro_y = W[2] * J[0] * W[0] - W[0] * J[2] * W[2];  // (W x JW)_y
  EXPECT_NEAR(c.torque[0], 0.0f, 1e-6f);
  EXPECT_NEAR(c.torque[1], J[1] * 3.0f + gyro_y, 1e-6f);
  EXPECT_NEAR(c.torque[2], 0.0f, 1e-6f);
}
