// Error-state EKF, prediction only: the nominal mechanization against exact motion and
// closed-form drift, the transition matrix against the nonlinear propagation, and the
// covariance against its closed-form growth. The Monte Carlo check against the
// simulator's IMU model is in sim/test/test_ekf_propagation.cpp.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <random>

#include "qr_ekf.h"

namespace {

constexpr float kG = 9.80665f;
constexpr float kDt = 1e-3f;

qr_ekf_params_t no_noise() { return {0.0f, 0.0f, 0.0f, 0.0f, kG}; }

qr_ekf_nominal_t level_at_origin() {
  qr_ekf_nominal_t x{};
  x.q[0] = 1.0f;
  return x;
}

float P(const qr_ekf_t& f, int i, int j) { return f.P[i * QR_EKF_N + j]; }

// Rotation vector of a unit quaternion (double, for error extraction).
std::array<double, 3> quat_log(const double q[4]) {
  double w = q[0], x = q[1], y = q[2], z = q[3];
  if (w < 0) { w = -w; x = -x; y = -y; z = -z; }
  const double n = std::sqrt(x * x + y * y + z * z);
  const double k = n < 1e-12 ? 2.0 / w : 2.0 * std::atan2(n, w) / n;
  return {k * x, k * y, k * z};
}

// Error state dx with x_true = x_est ⊞ dx.
std::array<double, 15> error_state(const qr_ekf_nominal_t& est, const qr_ekf_nominal_t& tru) {
  std::array<double, 15> dx{};
  for (int i = 0; i < 3; ++i) {
    dx[QR_EKF_P + i] = static_cast<double>(tru.p[i]) - est.p[i];
    dx[QR_EKF_V + i] = static_cast<double>(tru.v[i]) - est.v[i];
    dx[QR_EKF_BA + i] = static_cast<double>(tru.ba[i]) - est.ba[i];
    dx[QR_EKF_BG + i] = static_cast<double>(tru.bg[i]) - est.bg[i];
  }
  float qi[4] = {est.q[0], -est.q[1], -est.q[2], -est.q[3]}, dq[4];
  qr_quat_mul(qi, tru.q, dq);
  const double dqd[4] = {dq[0], dq[1], dq[2], dq[3]};
  const auto th = quat_log(dqd);
  for (int i = 0; i < 3; ++i) dx[QR_EKF_TH + i] = th[i];
  return dx;
}

qr_ekf_nominal_t boxplus(const qr_ekf_nominal_t& x, const std::array<double, 15>& dx) {
  qr_ekf_nominal_t y = x;
  for (int i = 0; i < 3; ++i) {
    y.p[i] += static_cast<float>(dx[QR_EKF_P + i]);
    y.v[i] += static_cast<float>(dx[QR_EKF_V + i]);
    y.ba[i] += static_cast<float>(dx[QR_EKF_BA + i]);
    y.bg[i] += static_cast<float>(dx[QR_EKF_BG + i]);
  }
  const float th[3] = {static_cast<float>(dx[QR_EKF_TH]), static_cast<float>(dx[QR_EKF_TH + 1]),
                       static_cast<float>(dx[QR_EKF_TH + 2])};
  float dq[4];
  qr_quat_exp(th, dq);
  qr_quat_mul(x.q, dq, y.q);
  return y;
}

}  // namespace

TEST(QrEkf, QuatExpMatchesAxisAngle) {
  const float r[3] = {0.3f, -1.2f, 0.4f};
  float q[4];
  qr_quat_exp(r, q);
  const double th = std::sqrt(0.09 + 1.44 + 0.16);
  EXPECT_NEAR(q[0], std::cos(th / 2), 1e-6);
  EXPECT_NEAR(q[2], -1.2 / th * std::sin(th / 2), 1e-6);
  const float small[3] = {1e-6f, 0.0f, -2e-6f};
  qr_quat_exp(small, q);
  EXPECT_FLOAT_EQ(q[0], 1.0f);
  EXPECT_NEAR(q[1], 0.5e-6, 1e-12);
}

TEST(QrEkf, FirstSampleOnlyStoresIt) {
  qr_ekf_t f;
  const float sig[15] = {};
  const auto x0 = level_at_origin();
  const auto prm = no_noise();
  qr_ekf_init(&f, &prm, &x0, sig);
  const float g[3] = {1, 2, 3}, a[3] = {4, 5, 6};
  qr_ekf_predict(&f, g, a, kDt);
  EXPECT_EQ(f.x.q[0], 1.0f);
  EXPECT_EQ(f.x.v[0], 0.0f);
  EXPECT_TRUE(f.have_prev);
}

TEST(QrEkf, HoveringStaysPut) {
  qr_ekf_t f;
  const float sig[15] = {};
  const auto x0 = level_at_origin();
  const auto prm = no_noise();
  qr_ekf_init(&f, &prm, &x0, sig);
  const float g[3] = {0, 0, 0}, a[3] = {0, 0, kG};
  for (int k = 0; k <= 10000; ++k) qr_ekf_predict(&f, g, a, kDt);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(f.x.p[i], 0.0f, 1e-4f);
    EXPECT_NEAR(f.x.v[i], 0.0f, 1e-5f);
  }
}

// An unmodelled accelerometer bias b: p_x = b t^2 / 2.
TEST(QrEkf, AccelBiasDriftsQuadratically) {
  qr_ekf_t f;
  const float sig[15] = {};
  const auto x0 = level_at_origin();
  const auto prm = no_noise();
  qr_ekf_init(&f, &prm, &x0, sig);
  const float b = 0.05f, g[3] = {0, 0, 0}, a[3] = {b, 0, kG};
  for (int k = 0; k <= 10000; ++k) qr_ekf_predict(&f, g, a, kDt);
  EXPECT_NEAR(f.x.p[0], 0.5 * 0.05 * 100.0, 2.5 * 1e-3);
  EXPECT_NEAR(f.x.v[0], 0.05 * 10.0, 0.5 * 1e-4);
}

// An unmodelled gyro bias b about y tilts the gravity vector by b t, so the vehicle
// "accelerates" at g sin(b t): p_x = g (b t - sin(b t)) / b^2 ~ g b t^3 / 6.
TEST(QrEkf, GyroBiasDriftsCubically) {
  qr_ekf_t f;
  const float sig[15] = {};
  const auto x0 = level_at_origin();
  const auto prm = no_noise();
  qr_ekf_init(&f, &prm, &x0, sig);
  const double b = 0.005, T = 10.0;
  const float g[3] = {0, static_cast<float>(b), 0}, a[3] = {0, 0, kG};
  for (int k = 0; k <= 10000; ++k) qr_ekf_predict(&f, g, a, kDt);
  const double want = kG * (b * T - std::sin(b * T)) / (b * b);
  EXPECT_NEAR(f.x.p[0], want, 1e-3 * want);  // 8.17 m
}

// Constant-altitude circle at speed r W with the nose along the velocity: the rotating
// body frame and the centripetal acceleration must both be integrated right.
TEST(QrEkf, TracksACircleFromExactImuSamples) {
  const double r = 3.0, W = 1.5, T = 10.0;  // 4.5 m/s, 6.75 m/s^2 centripetal
  auto imu = [&](double /*t*/, float gyro[3], float acc[3]) {
    // Body frame (yaw = W t + pi/2, level): centripetal acceleration points along -y body.
    gyro[0] = gyro[1] = 0.0f;
    gyro[2] = static_cast<float>(W);
    acc[0] = 0.0f;
    acc[1] = static_cast<float>(r * W * W);
    acc[2] = kG;
  };
  qr_ekf_t f;
  const float sig[15] = {};
  qr_ekf_nominal_t x0{};
  x0.p[0] = static_cast<float>(r);
  x0.v[1] = static_cast<float>(r * W);
  const float yaw0[3] = {0, 0, static_cast<float>(M_PI / 2)};
  qr_quat_exp(yaw0, x0.q);
  const auto prm = no_noise();
  qr_ekf_init(&f, &prm, &x0, sig);
  float g[3], a[3];
  for (int k = 0; k <= 10000; ++k) {
    imu(k * 1e-3, g, a);
    qr_ekf_predict(&f, g, a, kDt);
  }
  EXPECT_NEAR(f.x.p[0], r * std::cos(W * T), 0.01);
  EXPECT_NEAR(f.x.p[1], r * std::sin(W * T), 0.01);
  EXPECT_NEAR(f.x.p[2], 0.0, 1e-3);
  EXPECT_NEAR(f.x.v[0], -r * W * std::sin(W * T), 2e-3);
  EXPECT_NEAR(f.x.v[1], r * W * std::cos(W * T), 2e-3);
}

// Attitude under a non-commuting rate profile (coning), against a fine double-precision
// integration of q_dot = q ⊗ [0, w] / 2.
TEST(QrEkf, AttitudeFollowsConingMotion) {
  auto rate = [](double t, double w[3]) {
    w[0] = 2.0 * std::cos(5.0 * t);
    w[1] = 2.0 * std::sin(5.0 * t);
    w[2] = 0.3;
  };
  double q[4] = {1, 0, 0, 0};
  const int sub = 100;
  for (int k = 0; k < 10000 * sub; ++k) {  // midpoint rule at 10 us
    double w[3];
    rate((k + 0.5) * 1e-5, w);
    const double h = 0.5e-5;
    const double dq[4] = {-h * (q[1] * w[0] + q[2] * w[1] + q[3] * w[2]),
                          h * (q[0] * w[0] + q[2] * w[2] - q[3] * w[1]),
                          h * (q[0] * w[1] - q[1] * w[2] + q[3] * w[0]),
                          h * (q[0] * w[2] + q[1] * w[1] - q[2] * w[0])};
    double n = 0;
    for (int i = 0; i < 4; ++i) n += (q[i] + dq[i]) * (q[i] + dq[i]);
    for (int i = 0; i < 4; ++i) q[i] = (q[i] + dq[i]) / std::sqrt(n);
  }
  qr_ekf_t f;
  const float sig[15] = {};
  const auto x0 = level_at_origin();
  const auto prm = no_noise();
  qr_ekf_init(&f, &prm, &x0, sig);
  for (int k = 0; k <= 10000; ++k) {
    double w[3];
    rate(k * 1e-3, w);
    const float g[3] = {static_cast<float>(w[0]), static_cast<float>(w[1]), static_cast<float>(w[2])};
    const float a[3] = {0, 0, kG};
    qr_ekf_predict(&f, g, a, kDt);
  }
  const double qe[4] = {f.x.q[0], -f.x.q[1], -f.x.q[2], -f.x.q[3]};
  const double d[4] = {qe[0] * q[0] - qe[1] * q[1] - qe[2] * q[2] - qe[3] * q[3],
                       qe[0] * q[1] + qe[1] * q[0] + qe[2] * q[3] - qe[3] * q[2],
                       qe[0] * q[2] - qe[1] * q[3] + qe[2] * q[0] + qe[3] * q[1],
                       qe[0] * q[3] + qe[1] * q[2] - qe[2] * q[1] + qe[3] * q[0]};
  const auto th = quat_log(d);
  const double err = std::sqrt(th[0] * th[0] + th[1] * th[1] + th[2] * th[2]);
  EXPECT_LT(err, 2e-4) << "attitude error after 10 s of coning [rad]";  // float rounding
}

// The transition matrix against the nonlinear propagation: perturb the start state by
// dx, propagate both copies with the same IMU samples for 0.2 s, and compare the final
// error with the product of the per-step Phi applied to dx.
TEST(QrEkf, TransitionMatchesNonlinearPropagation) {
  std::mt19937 rng(7);
  std::normal_distribution<float> n01;
  for (int trial = 0; trial < 20; ++trial) {
    qr_ekf_nominal_t x{};
    const float r0[3] = {n01(rng), n01(rng), n01(rng)};
    qr_quat_exp(r0, x.q);
    for (int i = 0; i < 3; ++i) {
      x.v[i] = 2.0f * n01(rng);
      x.ba[i] = 0.1f * n01(rng);
      x.bg[i] = 0.02f * n01(rng);
    }
    std::array<double, 15> dx{};
    for (int i = 0; i < 15; ++i) dx[i] = 1e-3 * n01(rng);
    qr_ekf_nominal_t xt = boxplus(x, dx);

    // Product of the per-step transitions (double), linearized along the estimate.
    std::array<double, 225> Phi_tot{};
    for (int i = 0; i < 15; ++i) Phi_tot[i * 15 + i] = 1.0;
    float Phi[225];
    float g0[3], a0[3], g1[3], a1[3];
    auto sample = [&](int k, float g[3], float a[3]) {
      const double t = k * 1e-3;
      g[0] = static_cast<float>(1.0 * std::sin(3 * t));
      g[1] = static_cast<float>(-0.8 * std::cos(2 * t));
      g[2] = 0.5f;
      a[0] = static_cast<float>(3.0 * std::cos(4 * t));
      a[1] = static_cast<float>(2.0 * std::sin(t));
      a[2] = static_cast<float>(kG + 4.0 * std::sin(2 * t));
    };
    sample(0, g0, a0);
    for (int k = 1; k <= 200; ++k) {
      sample(k, g1, a1);
      qr_ekf_transition(&x, g0, a0, g1, a1, kDt, Phi);
      std::array<double, 225> nt{};
      for (int i = 0; i < 15; ++i)
        for (int j = 0; j < 15; ++j) {
          double acc = 0;
          for (int m = 0; m < 15; ++m) acc += static_cast<double>(Phi[i * 15 + m]) * Phi_tot[m * 15 + j];
          nt[i * 15 + j] = acc;
        }
      Phi_tot = nt;
      qr_ekf_propagate_nominal(&x, g0, a0, g1, a1, kG, kDt);
      qr_ekf_propagate_nominal(&xt, g0, a0, g1, a1, kG, kDt);
      std::copy(g1, g1 + 3, g0);
      std::copy(a1, a1 + 3, a0);
    }
    const auto got = error_state(x, xt);
    for (int i = 0; i < 15; ++i) {
      double want = 0;
      for (int j = 0; j < 15; ++j) want += Phi_tot[i * 15 + j] * dx[j];
      // Second-order terms are ~|dx|^2 ~ 1e-6 relative to dx; float rounding ~1e-6 m.
      EXPECT_NEAR(got[i], want, 2e-3 * std::abs(want) + 5e-6) << "trial " << trial << " state " << i;
    }
  }
}

// Covariance growth, level and stationary, against the closed forms for one noise
// source at a time (t = 10 s):
//   accel white N_a:   P_vv = N_a^2 t,    P_pp = N_a^2 t^3 / 3
//   gyro white N_g:    P_thth = N_g^2 t,  P_vv(x) = g^2 N_g^2 t^3 / 3
//   gyro bias s0:      P_pp(x) = (g s0 t^3 / 6)^2
//   accel bias s0:     P_pp = (s0 t^2 / 2)^2
TEST(QrEkf, CovarianceGrowsAsTheClosedForms) {
  const double T = 10.0, g = kG;
  const float gyro[3] = {0, 0, 0}, acc[3] = {0, 0, kG};
  auto run = [&](qr_ekf_params_t prm, const float sig[15]) {
    qr_ekf_t f;
    const auto x0 = level_at_origin();
    qr_ekf_init(&f, &prm, &x0, sig);
    for (int k = 0; k <= 10000; ++k) qr_ekf_predict(&f, gyro, acc, kDt);
    return f;
  };
  const float zero[15] = {};
  {
    auto prm = no_noise();
    prm.accel_noise = 1.86e-3f;
    const auto f = run(prm, zero);
    const double Na2 = 1.86e-3 * 1.86e-3;
    EXPECT_NEAR(P(f, QR_EKF_V, QR_EKF_V), Na2 * T, 1e-3 * Na2 * T);
    EXPECT_NEAR(P(f, QR_EKF_P + 2, QR_EKF_P + 2), Na2 * T * T * T / 3, 2e-3 * Na2 * T * T * T / 3);
  }
  {
    auto prm = no_noise();
    prm.gyro_noise = 1.87e-4f;
    const auto f = run(prm, zero);
    const double Ng2 = 1.87e-4 * 1.87e-4;
    EXPECT_NEAR(P(f, QR_EKF_TH, QR_EKF_TH), Ng2 * T, 1e-3 * Ng2 * T);
    const double want = g * g * Ng2 * T * T * T / 3;
    EXPECT_NEAR(P(f, QR_EKF_V, QR_EKF_V), want, 2e-3 * want);
    EXPECT_NEAR(P(f, QR_EKF_TH + 2, QR_EKF_TH + 2), Ng2 * T, 1e-3 * Ng2 * T);  // yaw: no coupling
  }
  {
    float sig[15] = {};
    sig[QR_EKF_BG] = sig[QR_EKF_BG + 1] = sig[QR_EKF_BG + 2] = 0.005f;
    const auto f = run(no_noise(), sig);
    const double want = std::pow(g * 0.005 * T * T * T / 6, 2);
    EXPECT_NEAR(P(f, QR_EKF_P, QR_EKF_P), want, 2e-3 * want);
    EXPECT_NEAR(P(f, QR_EKF_P + 1, QR_EKF_P + 1), want, 2e-3 * want);
    EXPECT_NEAR(P(f, QR_EKF_P + 2, QR_EKF_P + 2), 0.0, 1e-6);
  }
  {
    float sig[15] = {};
    sig[QR_EKF_BA] = sig[QR_EKF_BA + 1] = sig[QR_EKF_BA + 2] = 0.05f;
    const auto f = run(no_noise(), sig);
    const double want = std::pow(0.05 * T * T / 2, 2);
    for (int i = 0; i < 3; ++i) EXPECT_NEAR(P(f, QR_EKF_P + i, QR_EKF_P + i), want, 1e-3 * want);
  }
}
