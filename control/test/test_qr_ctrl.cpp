// Unit tests for the C control library.
#include <gtest/gtest.h>

#include <algorithm>

#include <cmath>
#include <numbers>

#include "qr_ctrl.h"
#include "qr_ctrl_gains.h"

namespace {

constexpr float kDt = 1e-3f;
constexpr double kPi = std::numbers::pi;

// Per-rotor geometry, duplicated here on purpose to check the C mixer independently.
constexpr float kSx[4] = {1, 1, -1, -1}, kSy[4] = {1, -1, -1, 1}, kSpin[4] = {-1, 1, -1, 1};

// Forward allocation: rotor speeds -> [thrust, tx, ty, tz].
void forward(const qr_ctrl_config_t& cfg, const float w[4], double out[4]) {
  const double a = cfg.arm / std::sqrt(2.0);
  for (int k = 0; k < 4; ++k) out[k] = 0.0;
  for (int i = 0; i < 4; ++i) {
    const double f = cfg.kf * w[i] * w[i];
    out[0] += f;
    out[1] += a * kSy[i] * f;
    out[2] += -a * kSx[i] * f;
    out[3] += -kSpin[i] * cfg.km * w[i] * w[i];
  }
}

qr_ctrl_config_t default_cfg() {
  qr_ctrl_config_t cfg;
  qr_ctrl_config_default(&cfg);
  return cfg;
}

}  // namespace

// ---------------- low-pass ----------------
TEST(Lpf1, UnityDcGainAndNoStartupTransient) {
  qr_lpf1_t f;
  qr_lpf1_init(&f, 100.0f, kDt);
  EXPECT_FLOAT_EQ(qr_lpf1_update(&f, 3.0f), 3.0f);  // primed with the first sample
  float y = 0.0f;
  for (int i = 0; i < 200; ++i) y = qr_lpf1_update(&f, 1.0f);
  EXPECT_NEAR(y, 1.0f, 1e-5f);
}

TEST(Lpf1, MinusThreeDbAtCutoff) {
  qr_lpf1_t f;
  const float fc = 50.0f;
  qr_lpf1_init(&f, fc, kDt);
  float peak = 0.0f;
  for (int i = 0; i < 2000; ++i) {
    const float y = qr_lpf1_update(&f, static_cast<float>(std::sin(2.0 * kPi * fc * i * kDt)));
    if (i > 1000) peak = std::fmax(peak, std::fabs(y));
  }
  EXPECT_NEAR(peak, 1.0 / std::sqrt(2.0), 0.02);  // Tustin warps the cutoff slightly
}

TEST(Lpf1, ZeroCutoffPassesThrough) {
  qr_lpf1_t f;
  qr_lpf1_init(&f, 0.0f, kDt);
  EXPECT_FLOAT_EQ(qr_lpf1_update(&f, 0.0f), 0.0f);
  EXPECT_FLOAT_EQ(qr_lpf1_update(&f, 5.0f), 5.0f);
}

// ---------------- PID ----------------
TEST(Pid, ProportionalOnly) {
  qr_pid_t p;
  qr_pid_init(&p, 2.0f, 0.0f, 0.0f, 0.0f, kDt, 100.0f, 100.0f);
  EXPECT_FLOAT_EQ(qr_pid_update(&p, 1.5f, 0.5f), 2.0f);
}

TEST(Pid, TrapezoidalIntegrator) {
  qr_pid_t p;
  qr_pid_init(&p, 0.0f, 10.0f, 0.0f, 0.0f, kDt, 100.0f, 100.0f);
  float u = 0.0f;
  for (int i = 0; i < 1000; ++i) u = qr_pid_update(&p, 1.0f, 0.0f);  // constant error 1 for 1 s
  EXPECT_NEAR(u, 10.0f, 1e-3f);  // e_prev is primed with the first error, so each step adds ki*dt*e
}

TEST(Pid, NoDerivativeKickOnSetpointStep) {
  qr_pid_t p;
  qr_pid_init(&p, 0.0f, 0.0f, 1.0f, 0.002f, kDt, 100.0f, 100.0f);
  qr_pid_update(&p, 0.0f, 0.0f);
  EXPECT_FLOAT_EQ(qr_pid_update(&p, 10.0f, 0.0f), 0.0f);  // setpoint jumped, measurement didn't
}

TEST(Pid, DerivativeOfMeasurementRamp) {
  // y = 2 t  ->  D output settles at -kd * 2.
  qr_pid_t p;
  qr_pid_init(&p, 0.0f, 0.0f, 0.5f, 0.002f, kDt, 100.0f, 100.0f);
  float u = 0.0f;
  for (int i = 0; i < 100; ++i) u = qr_pid_update(&p, 0.0f, 2.0f * i * kDt);
  EXPECT_NEAR(u, -1.0f, 1e-4f);
}

TEST(Pid, AntiWindupHoldsIntegratorWhileSaturated) {
  qr_pid_t p;
  qr_pid_init(&p, 1.0f, 50.0f, 0.0f, 0.0f, kDt, 1.0f, 100.0f);
  for (int i = 0; i < 2000; ++i) EXPECT_FLOAT_EQ(qr_pid_update(&p, 5.0f, 0.0f), 1.0f);
  EXPECT_LT(p.integ, 1.0f);  // a naive integrator would be at 100 (its clamp)
  // Error reverses: output must leave saturation right away, not after unwinding.
  EXPECT_LT(qr_pid_update(&p, -0.5f, 0.0f), 0.0f);
}

TEST(Pid, IntegratorClamp) {
  qr_pid_t p;
  qr_pid_init(&p, 0.0f, 100.0f, 0.0f, 0.0f, kDt, 100.0f, 2.0f);
  for (int i = 0; i < 1000; ++i) qr_pid_update(&p, 1.0f, 0.0f);
  EXPECT_FLOAT_EQ(p.integ, 2.0f);
}

// ---------------- mixer ----------------
TEST(Mixer, InvertsAllocationWhenFeasible) {
  const qr_ctrl_config_t cfg = default_cfg();
  qr_mixer_t m;
  qr_mixer_init(&m, cfg.arm, cfg.kf, cfg.km, cfg.rotor_speed_max);
  const float torque[3] = {0.2f, -0.15f, 0.03f};
  float w[4];
  EXPECT_FALSE(qr_mixer_update(&m, 11.0f, torque, w));
  double out[4];
  forward(cfg, w, out);
  EXPECT_NEAR(out[0], 11.0, 1e-4);
  for (int k = 0; k < 3; ++k) EXPECT_NEAR(out[k + 1], torque[k], 1e-5) << k;
}

TEST(Mixer, ScalesYawFirstToKeepRollPitch) {
  const qr_ctrl_config_t cfg = default_cfg();
  qr_mixer_t m;
  qr_mixer_init(&m, cfg.arm, cfg.kf, cfg.km, cfg.rotor_speed_max);
  const float torque[3] = {0.8f, 0.0f, 0.15f};  // big roll + big yaw at hover thrust
  float w[4];
  EXPECT_TRUE(qr_mixer_update(&m, 9.80665f, torque, w));
  double out[4];
  forward(cfg, w, out);
  EXPECT_NEAR(out[0], 9.80665, 1e-4);   // thrust kept
  EXPECT_NEAR(out[1], 0.8, 1e-5);       // roll kept
  EXPECT_GT(out[3], 0.0);               // yaw reduced but same sign
  EXPECT_LT(out[3], 0.15);
}

TEST(Mixer, RaisesCollectiveToKeepRollPitchNearZeroThrust) {
  // Fast descent: collective near zero, but a roll torque is still needed.
  const qr_ctrl_config_t cfg = default_cfg();
  qr_mixer_t m;
  qr_mixer_init(&m, cfg.arm, cfg.kf, cfg.km, cfg.rotor_speed_max);
  const float torque[3] = {0.3f, -0.1f, 0.0f};
  float w[4];
  EXPECT_TRUE(qr_mixer_update(&m, 0.5f, torque, w));
  double out[4];
  forward(cfg, w, out);
  EXPECT_NEAR(out[1], 0.3, 1e-5);   // roll and pitch kept exactly
  EXPECT_NEAR(out[2], -0.1, 1e-5);
  EXPECT_GT(out[0], 0.5);           // by raising the collective
  EXPECT_LT(*std::min_element(w, w + 4), 1.0f);  // just enough: one rotor at ~zero
}

TEST(Mixer, ScalesRollPitchOnlyWhenTheyCannotFitAtAnyThrust) {
  const qr_ctrl_config_t cfg = default_cfg();
  qr_mixer_t m;
  qr_mixer_init(&m, cfg.arm, cfg.kf, cfg.km, cfg.rotor_speed_max);
  const float torque[3] = {5.0f, 0.0f, 0.0f};  // needs > f_max between rotor pairs
  float w[4];
  EXPECT_TRUE(qr_mixer_update(&m, 9.80665f, torque, w));
  double out[4];
  forward(cfg, w, out);
  EXPECT_GT(out[1], 0.0);
  EXPECT_LT(out[1], 5.0);
  EXPECT_NEAR(std::abs(out[2]), 0.0, 1e-5);  // direction kept: no pitch appears
  for (float wi : w) {
    EXPECT_GE(wi, 0.0f);
    EXPECT_LE(wi, cfg.rotor_speed_max);
  }
}

TEST(Mixer, ClipsToRotorLimits) {
  const qr_ctrl_config_t cfg = default_cfg();
  qr_mixer_t m;
  qr_mixer_init(&m, cfg.arm, cfg.kf, cfg.km, cfg.rotor_speed_max);
  const float torque[3] = {0, 0, 0};
  float w[4];
  EXPECT_TRUE(qr_mixer_update(&m, 1000.0f, torque, w));
  for (float wi : w) EXPECT_FLOAT_EQ(wi, cfg.rotor_speed_max);
  EXPECT_TRUE(qr_mixer_update(&m, -1.0f, torque, w));
  for (float wi : w) EXPECT_FLOAT_EQ(wi, 0.0f);
}

// ---------------- attitude ----------------
TEST(Attitude, RollErrorGivesPositiveRollRate) {
  const float kp[3] = {8, 8, 2}, lim[3] = {10, 10, 10};
  const float q[4] = {1, 0, 0, 0};
  const double h = 0.5 * 10.0 * kPi / 180.0;
  const float q_sp[4] = {static_cast<float>(std::cos(h)), static_cast<float>(std::sin(h)), 0, 0};
  float sp[3];
  qr_att_rate_setpoint(kp, lim, q, q_sp, sp);
  EXPECT_NEAR(sp[0], 8.0 * 2.0 * std::sin(h), 1e-5);  // ~ kp * 10 deg in rad
  EXPECT_NEAR(sp[1], 0.0f, 1e-6f);
  EXPECT_NEAR(sp[2], 0.0f, 1e-6f);
}

TEST(Attitude, ErrorIsInBodyFrame) {
  // Yawed 90 deg, asked to pitch: the body must see a pure body-pitch error.
  const float kp[3] = {1, 1, 1}, lim[3] = {10, 10, 10};
  const double c = std::cos(kPi / 4), s = std::sin(kPi / 4), h = 0.05;
  const float q[4] = {static_cast<float>(c), 0, 0, static_cast<float>(s)};          // yaw 90
  // q_sp = q * pitch(0.1 rad) -> desired = same yaw, pitched in the body frame
  const float q_sp[4] = {static_cast<float>(c * std::cos(h)), static_cast<float>(-s * std::sin(h)),
                         static_cast<float>(c * std::sin(h)), static_cast<float>(s * std::cos(h))};
  float sp[3];
  qr_att_rate_setpoint(kp, lim, q, q_sp, sp);
  EXPECT_NEAR(sp[0], 0.0f, 1e-6f);
  EXPECT_NEAR(sp[1], 2.0 * std::sin(h), 1e-6);
  EXPECT_NEAR(sp[2], 0.0f, 1e-6f);
}

TEST(Attitude, SameRotationWithFlippedSignIsZeroError) {
  const float kp[3] = {8, 8, 2}, lim[3] = {10, 10, 10};
  const float q[4] = {0.6f, 0.8f, 0, 0}, q_sp[4] = {-0.6f, -0.8f, 0, 0};
  float sp[3];
  qr_att_rate_setpoint(kp, lim, q, q_sp, sp);
  for (float v : sp) EXPECT_NEAR(v, 0.0f, 1e-6f);
}

TEST(Attitude, RateSetpointIsClamped) {
  const float kp[3] = {8, 8, 2}, lim[3] = {1, 1, 1};
  const float q[4] = {1, 0, 0, 0}, q_sp[4] = {0.7071f, 0.7071f, 0, 0};  // 90 deg roll
  float sp[3];
  qr_att_rate_setpoint(kp, lim, q, q_sp, sp);
  EXPECT_FLOAT_EQ(sp[0], 1.0f);
}

TEST(Attitude, SmallYawErrorUsesYawGain) {
  const float kp[3] = {8, 8, 2}, lim[3] = {10, 10, 10};
  const float q[4] = {1, 0, 0, 0};
  const double h = 0.5 * 0.02;  // 0.02 rad yaw error
  const float q_sp[4] = {static_cast<float>(std::cos(h)), 0, 0, static_cast<float>(std::sin(h))};
  float sp[3];
  qr_att_rate_setpoint(kp, lim, q, q_sp, sp);
  EXPECT_NEAR(sp[2], 2.0 * 0.02, 1e-4);  // kp_yaw * error, unchanged by the yaw weight
  EXPECT_NEAR(sp[0], 0.0f, 1e-6f);
  EXPECT_NEAR(sp[1], 0.0f, 1e-6f);
}

TEST(Attitude, TiltHasPriorityOverHeading) {
  // Asked to roll 40 deg and yaw 90 deg at once: the rate setpoint must point the
  // thrust axis straight at the target (pure body roll here), with yaw as a minor term.
  const float kp[3] = {8, 8, 2}, lim[3] = {100, 100, 100};
  const float q[4] = {1, 0, 0, 0};
  const double r = 40.0 * kPi / 180.0, y = kPi / 2;
  // q_sp = Rx(r) * Rz(y): its thrust axis is exactly that of a pure 40 deg roll.
  const double cr = std::cos(r / 2), sr = std::sin(r / 2), cy = std::cos(y / 2), sy = std::sin(y / 2);
  const float q_sp[4] = {static_cast<float>(cr * cy), static_cast<float>(sr * cy),
                         static_cast<float>(-sr * sy), static_cast<float>(cr * sy)};
  float sp[3];
  qr_att_rate_setpoint(kp, lim, q, q_sp, sp);
  // Roll dominates; pitch only from the small yaw part (w = 0.25 of 90 deg).
  EXPECT_GT(sp[0], 4.0f);
  EXPECT_LT(std::abs(sp[1]), 0.3f * sp[0]);
  EXPECT_GT(sp[2], 0.0f);
}

// ---------------- complete controller ----------------
TEST(Ctrl, DefaultConfigUsesGeneratedGains) {
  const qr_ctrl_config_t cfg = default_cfg();
  const float kp[3] = QR_RATE_KP, att[3] = QR_ATT_KP;
  for (int i = 0; i < 3; ++i) {
    EXPECT_FLOAT_EQ(cfg.rate_kp[i], kp[i]);
    EXPECT_FLOAT_EQ(cfg.att_kp[i], att[i]);
    EXPECT_GT(cfg.rate_out_limit[i], 0.0f);
  }
  // Roll limit = available torque / Jxx = 4 (arm/sqrt2) (mg/4) / Jxx ~ 144 rad/s^2.
  EXPECT_NEAR(cfg.rate_out_limit[0], 4 * 0.17 / std::sqrt(2.0) * 9.80665 / 4 / 0.0082, 0.1);
}

TEST(Ctrl, HoverAtRestCommandsHoverSpeed) {
  const qr_ctrl_config_t cfg = default_cfg();
  qr_ctrl_t c;
  qr_ctrl_init(&c, &cfg);
  const float gyro[3] = {0, 0, 0};
  float w[4];
  for (int i = 0; i < 10; ++i) qr_ctrl_rate_step(&c, gyro, 9.80665f, w);
  const double w_hover = std::sqrt(9.80665 / (4 * cfg.kf));
  for (float wi : w) EXPECT_NEAR(wi, w_hover, 1e-2);
  EXPECT_FALSE(c.saturated);
}
