#include "qsim/ekf_drift.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "qr_ekf.h"
#include "qsim/quat.hpp"
#include "qsim/trajectory.hpp"

namespace qsim {

namespace {

using Vec15 = Eigen::Matrix<double, 15, 1>;
using Mat15 = Eigen::Matrix<double, 15, 15>;

}  // namespace

// Wilson-Hilferty: within 0.1% for k > 100.
double chi2_quantile(double k, double z) {
  const double a = 2.0 / (9.0 * k);
  return k * std::pow(1.0 - a + z * std::sqrt(a), 3.0);
}

// The truth flight: the cascaded C controller on ideal sensors, so the trajectory is the
// same for every IMU realization.
std::vector<Truth> fly_truth(const std::string& trajectory, double duration) {
  ClosedLoopConfig lc;
  lc.controller = Controller::Cascaded;
  lc.ideal_sensors = true;
  ClosedLoop loop(lc);
  const Vec3 c(0, 0, 10);
  if (trajectory == "hover") {
    loop.set_reference(hold(c));
  } else if (trajectory == "figure8") {
    loop.set_reference(figure8(c, 2.0, 1.0, 8.0));
  } else {
    throw std::invalid_argument("trajectory must be hover or figure8");
  }
  loop.start_on_reference();
  const auto n = static_cast<std::size_t>(std::lround(duration / 1e-3));
  std::vector<Truth> out;
  out.reserve(n + 1);
  const Environment env{};
  for (std::size_t k = 0; k <= n; ++k) {
    out.push_back(Truth{loop.time(), loop.state().body, loop.quad().specific_force(loop.state(), env)});
    loop.step(env);
  }
  return out;
}

namespace {

void to_f(const Vec3& v, float out[3]) {
  for (int i = 0; i < 3; ++i) out[i] = static_cast<float>(v(i));
}

}  // namespace

double hover_horizontal_variance(const ImuParams& p, double t, double g) {
  const double t2 = t * t, t3 = t2 * t, t5 = t3 * t2, t7 = t5 * t2;
  const double acc_bias = 0.5 * p.accel_bias_initial * t2;
  const double gyro_bias = g * p.gyro_bias_initial * t3 / 6.0;
  return acc_bias * acc_bias + gyro_bias * gyro_bias                             // turn-on biases
         + p.accel_noise_density * p.accel_noise_density * t3 / 3.0               // accel white
         + g * g * p.gyro_noise_density * p.gyro_noise_density * t5 / 20.0        // gyro white
         + p.accel_bias_random_walk * p.accel_bias_random_walk * t5 / 20.0        // accel bias RW
         + g * g * p.gyro_bias_random_walk * p.gyro_bias_random_walk * t7 / 252.0;  // gyro bias RW
}

double hover_vertical_variance(const ImuParams& p, double t) {
  const double t2 = t * t, t3 = t2 * t, t5 = t3 * t2;
  const double acc_bias = 0.5 * p.accel_bias_initial * t2;
  return acc_bias * acc_bias + p.accel_noise_density * p.accel_noise_density * t3 / 3.0 +
         p.accel_bias_random_walk * p.accel_bias_random_walk * t5 / 20.0;
}

DriftResult run_ekf_drift(const DriftConfig& cfg) {
  const std::vector<Truth> truth = fly_truth(cfg.trajectory, cfg.duration);
  const double gravity = QuadParams{}.body.gravity;
  const int every = static_cast<int>(std::lround(cfg.record_every / 1e-3));
  const std::size_t npts = (truth.size() - 1) / static_cast<std::size_t>(every) + 1;

  struct Acc {
    double pos_h = 0, pos_h_var = 0, pos_v = 0, pos_v_var = 0, vel = 0, vel_var = 0;
    double tilt = 0, tilt_var = 0, yaw = 0, yaw_var = 0, nees = 0;
    double nees_pos = 0, nees_vel = 0, nees_att = 0, p_rel_err = 0;
  };
  std::vector<Acc> acc(npts);

  qr_ekf_params_t prm{};  // the GPS / barometer drifts and the gate are unused here
  prm.gyro_noise = static_cast<float>(cfg.imu.gyro_noise_density);
  prm.accel_noise = static_cast<float>(cfg.imu.accel_noise_density);
  prm.gyro_bias_rw = static_cast<float>(cfg.imu.gyro_bias_random_walk);
  prm.accel_bias_rw = static_cast<float>(cfg.imu.accel_bias_random_walk);
  prm.gravity = static_cast<float>(gravity);
  // Initial uncertainty: 1 cm, 1 cm/s, 1 mrad (as after an alignment), and the IMU's
  // turn-on bias spread. The filter's start is drawn from it, so the run is consistent
  // from t = 0.
  constexpr double kP0 = 0.01, kV0 = 0.01, kTh0 = 1e-3;
  float sigma0[QR_EKF_N] = {};  // the GPS and barometer drifts stay unmodelled (zero) here
  for (int i = 0; i < 3; ++i) {
    sigma0[QR_EKF_P + i] = static_cast<float>(kP0);
    sigma0[QR_EKF_V + i] = static_cast<float>(kV0);
    sigma0[QR_EKF_TH + i] = static_cast<float>(kTh0);
    sigma0[QR_EKF_BA + i] = static_cast<float>(cfg.imu.accel_bias_initial);
    sigma0[QR_EKF_BG + i] = static_cast<float>(cfg.imu.gyro_bias_initial);
  }

  qr_ekf_t f;
  for (int run = 0; run < cfg.runs; ++run) {
    const std::uint64_t seed = cfg.first_seed + static_cast<std::uint64_t>(run);
    Imu imu(cfg.imu, seed);
    Rng init_rng(seed, 99);
    const State& s0 = truth.front().x;
    qr_ekf_nominal_t x0{};
    to_f(s0.p - kP0 * init_rng.normal3(), x0.p);
    to_f(s0.v - kV0 * init_rng.normal3(), x0.v);
    const Quat q0 = s0.q * quat::exp(-kTh0 * init_rng.normal3());
    x0.q[0] = static_cast<float>(q0.w());
    x0.q[1] = static_cast<float>(q0.x());
    x0.q[2] = static_cast<float>(q0.y());
    x0.q[3] = static_cast<float>(q0.z());
    qr_ekf_init(&f, &prm, &x0, sigma0);
    // The same covariance propagated in double alongside (same Phi, same Qd): the
    // reference for the full-state NEES, and a measure of the float filter's rounding.
    // Only the 15 vehicle states: the drift states have no covariance in this study.
    Mat15 Pd = Mat15::Zero();
    for (int i = 0; i < 15; ++i) Pd(i, i) = static_cast<double>(sigma0[i]) * sigma0[i];
    float qd[QR_EKF_N];
    qr_ekf_process_noise(&prm, 1e-3f, qd);
    Mat15 Qd = Mat15::Zero();
    for (int i = 0; i < 15; ++i) Qd(i, i) = qd[i];  // the vehicle block of the 19

    for (std::size_t k = 0; k < truth.size(); ++k) {
      const ImuSample m = imu.sample(truth[k]);
      float g[3], a[3];
      to_f(m.gyro, g);
      to_f(m.accel, a);
      qr_ekf_predict(&f, g, a, 1e-3f);
      if (k > 0) {
        Mat15 Phi;  // qr_ekf_predict leaves this interval's transition in scratch[0]
        for (int i = 0; i < 15; ++i)
          for (int j = 0; j < 15; ++j) Phi(i, j) = f.scratch[0][i * QR_EKF_N + j];
        Pd = Phi * Pd * Phi.transpose() + Qd;
      }
      if (k % static_cast<std::size_t>(every) != 0) continue;

      const State& x = truth[k].x;
      const Quat qe(f.x.q[0], f.x.q[1], f.x.q[2], f.x.q[3]);
      Vec15 dx;
      for (int i = 0; i < 3; ++i) {
        dx(QR_EKF_P + i) = x.p(i) - f.x.p[i];
        dx(QR_EKF_V + i) = x.v(i) - f.x.v[i];
        dx(QR_EKF_BA + i) = imu.accel_bias()(i) - f.x.ba[i];
        dx(QR_EKF_BG + i) = imu.gyro_bias()(i) - f.x.bg[i];
      }
      dx.segment<3>(QR_EKF_TH) = quat::log(qe.conjugate() * x.q);
      Mat15 P;
      for (int i = 0; i < 15; ++i)
        for (int j = 0; j < 15; ++j) P(i, j) = f.P[i * QR_EKF_N + j];

      Acc& A = acc[k / static_cast<std::size_t>(every)];
      A.pos_h += dx.segment<2>(QR_EKF_P).squaredNorm();
      A.pos_h_var += P(0, 0) + P(1, 1);
      A.pos_v += dx(QR_EKF_P + 2) * dx(QR_EKF_P + 2);
      A.pos_v_var += P(2, 2);
      A.vel += dx.segment<3>(QR_EKF_V).squaredNorm();
      A.vel_var += P(3, 3) + P(4, 4) + P(5, 5);
      A.tilt += dx.segment<2>(QR_EKF_TH).squaredNorm();
      A.tilt_var += P(6, 6) + P(7, 7);
      A.yaw += dx(QR_EKF_TH + 2) * dx(QR_EKF_TH + 2);
      A.yaw_var += P(8, 8);
      A.nees += dx.dot(Pd.ldlt().solve(dx));
      auto block_nees = [&](int i0) {
        const Eigen::Matrix3d B = P.block<3, 3>(i0, i0);
        const Vec3 d = dx.segment<3>(i0);
        return d.dot(B.ldlt().solve(d));
      };
      A.nees_pos += block_nees(QR_EKF_P);
      A.nees_vel += block_nees(QR_EKF_V);
      A.nees_att += block_nees(QR_EKF_TH);
      double rel = 0.0;
      for (int i = 0; i < 15; ++i) rel = std::max(rel, std::abs(P(i, i) - Pd(i, i)) / Pd(i, i));
      A.p_rel_err = std::max(A.p_rel_err, rel);
    }
  }

  DriftResult res;
  const double n = cfg.runs;
  res.anees_lo = chi2_quantile(15.0 * n, -1.959964) / n;
  res.anees_hi = chi2_quantile(15.0 * n, 1.959964) / n;
  res.block_lo = chi2_quantile(3.0 * n, -1.959964) / n;
  res.block_hi = chi2_quantile(3.0 * n, 1.959964) / n;
  int in_band = 0, blocks_in_band = 0;
  for (std::size_t i = 0; i < npts; ++i) {
    const Acc& A = acc[i];
    DriftPoint p{};
    p.t = truth[i * static_cast<std::size_t>(every)].t;
    p.pos_h_rms = std::sqrt(A.pos_h / n);
    p.pos_h_sigma = std::sqrt(A.pos_h_var / n);
    p.pos_v_rms = std::sqrt(A.pos_v / n);
    p.pos_v_sigma = std::sqrt(A.pos_v_var / n);
    p.vel_rms = std::sqrt(A.vel / n);
    p.vel_sigma = std::sqrt(A.vel_var / n);
    p.tilt_rms = std::sqrt(A.tilt / n);
    p.tilt_sigma = std::sqrt(A.tilt_var / n);
    p.yaw_rms = std::sqrt(A.yaw / n);
    p.yaw_sigma = std::sqrt(A.yaw_var / n);
    p.anees = A.nees / n;
    p.anees_pos = A.nees_pos / n;
    p.anees_vel = A.nees_vel / n;
    p.anees_att = A.nees_att / n;
    p.p_float_rel_err = A.p_rel_err;
    res.p_float_rel_err_max = std::max(res.p_float_rel_err_max, A.p_rel_err);
    auto in = [&](double v) { return v >= res.block_lo && v <= res.block_hi; };
    if (i > 0 && in(p.anees_pos) && in(p.anees_vel) && in(p.anees_att)) ++blocks_in_band;
    // Plus the initial errors: p0, v0 t, and the tilt's g th0 t^2 / 2 (horizontal only).
    const double t = p.t, v0 = kV0 * t, th0 = 0.5 * gravity * kTh0 * t * t;
    p.pos_h_closed_form =
        std::sqrt(2.0 * (kP0 * kP0 + v0 * v0 + th0 * th0 + hover_horizontal_variance(cfg.imu, t, gravity)));
    p.pos_v_closed_form = std::sqrt(kP0 * kP0 + v0 * v0 + hover_vertical_variance(cfg.imu, t));
    if (i > 0 && p.anees >= res.anees_lo && p.anees <= res.anees_hi) ++in_band;
    res.points.push_back(p);
  }
  res.in_band_fraction = npts > 1 ? static_cast<double>(in_band) / static_cast<double>(npts - 1) : 0.0;
  res.blocks_in_band_fraction =
      npts > 1 ? static_cast<double>(blocks_in_band) / static_cast<double>(npts - 1) : 0.0;
  return res;
}

}  // namespace qsim
