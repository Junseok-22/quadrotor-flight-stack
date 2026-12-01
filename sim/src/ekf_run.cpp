#include "qsim/ekf_run.hpp"

#include <Eigen/Cholesky>
#include <cmath>

#include "qsim/ekf_drift.hpp"
#include "qsim/quat.hpp"

namespace qsim {

namespace {

constexpr int N = QR_EKF_N;
using VecN = Eigen::Matrix<double, N, 1>;
using MatN = Eigen::Matrix<double, N, N>;

void to_f(const Vec3& v, float out[3]) {
  for (int i = 0; i < 3; ++i) out[i] = static_cast<float>(v(i));
}

double nees(const MatN& P, const VecN& dx, int i0, int n) {
  const Eigen::MatrixXd B = P.block(i0, i0, n, n);
  const Eigen::VectorXd d = dx.segment(i0, n);
  return d.dot(B.ldlt().solve(d));
}

}  // namespace

qr_ekf_params_t ekf_params_for(const SensorParams& s, bool model_drifts, float gate_sigma) {
  qr_ekf_params_t p{};
  p.gyro_noise = static_cast<float>(s.imu.gyro_noise_density);
  p.accel_noise = static_cast<float>(s.imu.accel_noise_density);
  p.gyro_bias_rw = static_cast<float>(s.imu.gyro_bias_random_walk);
  p.accel_bias_rw = static_cast<float>(s.imu.accel_bias_random_walk);
  p.gravity = static_cast<float>(QuadParams{}.body.gravity);
  if (model_drifts) {
    to_f(s.gps.pos_drift_sigma, p.gps_drift_sigma);
    p.gps_drift_tau = static_cast<float>(s.gps.pos_drift_tau);
    p.baro_drift_sigma = static_cast<float>(s.baro.drift_sigma);
    p.baro_drift_tau = static_cast<float>(s.baro.drift_tau);
  }
  to_f(s.mag.field_world, p.mag_field);
  p.gate_sigma = gate_sigma;
  return p;
}

EkfRunResult run_ekf(const EkfRunConfig& cfg) {
  const std::vector<Truth> truth = fly_truth(cfg.trajectory, cfg.duration);
  const double dt = 1e-3;
  const int every = static_cast<int>(std::lround(cfg.record_every / dt));
  const std::size_t npts = (truth.size() - 1) / static_cast<std::size_t>(every) + 1;
  const SensorParams& sp = cfg.sensors;
  const qr_ekf_params_t prm = ekf_params_for(sp, cfg.model_drifts, cfg.gate_sigma);

  // Measurement noise the filter is told. Without the drift states, the slow errors are
  // folded into white noise of the same total variance.
  float gps_pos_sigma[3], gps_vel_sigma[3];
  for (int i = 0; i < 3; ++i) {
    const double w = sp.gps.pos_noise(i), d = cfg.model_drifts ? 0.0 : sp.gps.pos_drift_sigma(i);
    gps_pos_sigma[i] = static_cast<float>(std::sqrt(w * w + d * d));
    gps_vel_sigma[i] = static_cast<float>(sp.gps.vel_noise(i));
  }
  const double bd = cfg.model_drifts ? 0.0 : sp.baro.drift_sigma;
  const float baro_sigma = static_cast<float>(std::sqrt(sp.baro.noise * sp.baro.noise + bd * bd));
  const float mag_sigma = static_cast<float>(sp.mag.noise);

  // Initial uncertainty, and the filter's start drawn from it: 1 m, 0.2 m/s, 1 deg of
  // tilt, 6 deg of heading, the IMU's turn-on bias spreads, the drifts' stationary spreads.
  float sigma0[N] = {};
  for (int i = 0; i < 3; ++i) {
    sigma0[QR_EKF_P + i] = 1.0f;
    sigma0[QR_EKF_V + i] = 0.2f;
    sigma0[QR_EKF_BA + i] = static_cast<float>(sp.imu.accel_bias_initial);
    sigma0[QR_EKF_BG + i] = static_cast<float>(sp.imu.gyro_bias_initial);
    sigma0[QR_EKF_DG + i] = prm.gps_drift_sigma[i];
  }
  sigma0[QR_EKF_TH] = sigma0[QR_EKF_TH + 1] = 0.0175f;
  sigma0[QR_EKF_TH + 2] = 0.1f;
  sigma0[QR_EKF_DB] = prm.baro_drift_sigma;

  struct Acc {
    double pos_h = 0, pos_h_var = 0, pos_v = 0, pos_v_var = 0, vel = 0, vel_var = 0;
    double tilt = 0, tilt_var = 0, yaw = 0, yaw_var = 0, ba = 0, ba_var = 0, bg = 0, bg_var = 0;
    double nees15 = 0, nees19 = 0, nees_pos = 0, nees_vel = 0, nees_att = 0;
  };
  std::vector<Acc> acc(npts);
  double gps_h = 0, gps_v = 0, baro_e = 0;
  std::uint64_t n_gps = 0, n_baro = 0;

  EkfRunResult res;
  qr_ekf_t f;
  for (int run = 0; run < cfg.runs; ++run) {
    const std::uint64_t seed = cfg.first_seed + static_cast<std::uint64_t>(run);
    SensorSuite sens(sp, seed, dt);
    Rng init_rng(seed, 99);
    const State& s0 = truth.front().x;
    qr_ekf_nominal_t x0{};
    for (int i = 0; i < 3; ++i) {
      x0.p[i] = static_cast<float>(s0.p(i) - sigma0[QR_EKF_P + i] * init_rng.normal());
      x0.v[i] = static_cast<float>(s0.v(i) - sigma0[QR_EKF_V + i] * init_rng.normal());
    }
    const Vec3 th0(sigma0[QR_EKF_TH] * init_rng.normal(), sigma0[QR_EKF_TH + 1] * init_rng.normal(),
                   sigma0[QR_EKF_TH + 2] * init_rng.normal());
    const Quat q0 = s0.q * quat::exp(-th0);
    x0.q[0] = static_cast<float>(q0.w());
    x0.q[1] = static_cast<float>(q0.x());
    x0.q[2] = static_cast<float>(q0.y());
    x0.q[3] = static_cast<float>(q0.z());
    qr_ekf_init(&f, &prm, &x0, sigma0);

    for (std::size_t k = 0; k < truth.size(); ++k) {
      const SensorOutput m = sens.update(k, truth[k]);
      float g[3], a[3];
      to_f(m.imu->gyro, g);
      to_f(m.imu->accel, a);
      qr_ekf_predict(&f, g, a, static_cast<float>(dt));
      if (m.baro) {
        qr_ekf_update_baro(&f, static_cast<float>(m.baro->altitude_m), baro_sigma);
        baro_e += std::pow(m.baro->altitude_m - truth[k].x.p.z(), 2);
        ++n_baro;
      }
      if (m.mag) {
        float b[3];
        to_f(m.mag->field_ut, b);
        qr_ekf_update_mag(&f, b, mag_sigma);
      }
      if (m.gps) {
        float pos[3], vel[3];
        to_f(m.gps->pos, pos);
        to_f(m.gps->vel, vel);
        qr_ekf_update_gps(&f, pos, vel, static_cast<float>(m.gps->t_arrival - m.gps->t_valid), gps_pos_sigma,
                          gps_vel_sigma);
        const auto kv = static_cast<std::size_t>(std::lround(m.gps->t_valid / dt));
        const Vec3 e = m.gps->pos - truth[kv].x.p;
        gps_h += e.head<2>().squaredNorm();
        gps_v += e.z() * e.z();
        ++n_gps;
      }
      if (k % static_cast<std::size_t>(every) != 0) continue;

      const State& x = truth[k].x;
      const Quat qe(f.x.q[0], f.x.q[1], f.x.q[2], f.x.q[3]);
      VecN dx = VecN::Zero();
      for (int i = 0; i < 3; ++i) {
        dx(QR_EKF_P + i) = x.p(i) - f.x.p[i];
        dx(QR_EKF_V + i) = x.v(i) - f.x.v[i];
        dx(QR_EKF_BA + i) = sens.imu().accel_bias()(i) - f.x.ba[i];
        dx(QR_EKF_BG + i) = sens.imu().gyro_bias()(i) - f.x.bg[i];
        dx(QR_EKF_DG + i) = sens.gps().drift()(i) - f.x.dg[i];
      }
      dx(QR_EKF_DB) = sens.baro().drift() - f.x.db;
      dx.segment<3>(QR_EKF_TH) = quat::log(qe.conjugate() * x.q);
      MatN P;
      for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j) P(i, j) = f.P[i * N + j];

      Acc& A = acc[k / static_cast<std::size_t>(every)];
      A.pos_h += dx.segment<2>(QR_EKF_P).squaredNorm();
      A.pos_h_var += P(0, 0) + P(1, 1);
      A.pos_v += dx(QR_EKF_P + 2) * dx(QR_EKF_P + 2);
      A.pos_v_var += P(2, 2);
      A.vel += dx.segment<3>(QR_EKF_V).squaredNorm();
      A.vel_var += P.block<3, 3>(QR_EKF_V, QR_EKF_V).trace();
      A.tilt += dx.segment<2>(QR_EKF_TH).squaredNorm();
      A.tilt_var += P(6, 6) + P(7, 7);
      A.yaw += dx(QR_EKF_TH + 2) * dx(QR_EKF_TH + 2);
      A.yaw_var += P(8, 8);
      A.ba += dx.segment<3>(QR_EKF_BA).squaredNorm();
      A.ba_var += P.block<3, 3>(QR_EKF_BA, QR_EKF_BA).trace();
      A.bg += dx.segment<3>(QR_EKF_BG).squaredNorm();
      A.bg_var += P.block<3, 3>(QR_EKF_BG, QR_EKF_BG).trace();
      A.nees15 += nees(P, dx, 0, 15);
      A.nees19 += cfg.model_drifts ? nees(P, dx, 0, N) : nees(P, dx, 0, 15);
      A.nees_pos += nees(P, dx, QR_EKF_P, 3);
      A.nees_vel += nees(P, dx, QR_EKF_V, 3);
      A.nees_att += nees(P, dx, QR_EKF_TH, 3);
    }
    res.fused += f.gps.fused + f.baro.fused + f.mag.fused;
    res.rejected += f.gps.rejected + f.baro.rejected + f.mag.rejected;
  }

  const double n = cfg.runs;
  auto band = [&](double k, double& lo, double& hi) {
    lo = chi2_quantile(k * n, -1.959964) / n;
    hi = chi2_quantile(k * n, 1.959964) / n;
  };
  band(15, res.band15_lo, res.band15_hi);
  band(cfg.model_drifts ? 19 : 15, res.band19_lo, res.band19_hi);
  band(3, res.band3_lo, res.band3_hi);
  auto in = [](double v, double lo, double hi) { return v >= lo && v <= hi; };
  int in15 = 0, in19 = 0, in3 = 0, scored = 0;
  double sq_pos_h = 0, sq_pos_v = 0, sq_vel = 0, sq_tilt = 0, sq_yaw = 0, sq_ba = 0, sq_bg = 0, an15 = 0, an19 = 0;
  for (std::size_t i = 0; i < npts; ++i) {
    const Acc& A = acc[i];
    EkfPoint p{};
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
    p.ba_rms = std::sqrt(A.ba / n);
    p.ba_sigma = std::sqrt(A.ba_var / n);
    p.bg_rms = std::sqrt(A.bg / n);
    p.bg_sigma = std::sqrt(A.bg_var / n);
    p.anees_vehicle = A.nees15 / n;
    p.anees_full = A.nees19 / n;
    p.anees_pos = A.nees_pos / n;
    p.anees_vel = A.nees_vel / n;
    p.anees_att = A.nees_att / n;
    res.points.push_back(p);
    if (i == 0) continue;
    in15 += in(p.anees_vehicle, res.band15_lo, res.band15_hi);
    in19 += in(p.anees_full, res.band19_lo, res.band19_hi);
    in3 += in(p.anees_pos, res.band3_lo, res.band3_hi) && in(p.anees_vel, res.band3_lo, res.band3_hi) &&
           in(p.anees_att, res.band3_lo, res.band3_hi);
    if (p.t + 1e-9 < cfg.score_from) continue;
    ++scored;
    sq_pos_h += A.pos_h / n;
    sq_pos_v += A.pos_v / n;
    sq_vel += A.vel / n;
    sq_tilt += A.tilt / n;
    sq_yaw += A.yaw / n;
    sq_ba += A.ba / n;
    sq_bg += A.bg / n;
    an15 += p.anees_vehicle;
    an19 += p.anees_full;
  }
  const double m = static_cast<double>(npts - 1);
  res.vehicle_in_band = in15 / m;
  res.full_in_band = in19 / m;
  res.blocks_in_band = in3 / m;
  const double s = scored > 0 ? scored : 1;
  res.rmse_pos_h = std::sqrt(sq_pos_h / s);
  res.rmse_pos_v = std::sqrt(sq_pos_v / s);
  res.rmse_vel = std::sqrt(sq_vel / s);
  res.rmse_tilt = std::sqrt(sq_tilt / s);
  res.rmse_yaw = std::sqrt(sq_yaw / s);
  res.rmse_ba = std::sqrt(sq_ba / s);
  res.rmse_bg = std::sqrt(sq_bg / s);
  res.mean_anees_vehicle = an15 / s;
  res.mean_anees_full = an19 / s;
  res.gps_rmse_h = std::sqrt(gps_h / static_cast<double>(n_gps));
  res.gps_rmse_v = std::sqrt(gps_v / static_cast<double>(n_gps));
  res.baro_rmse = std::sqrt(baro_e / static_cast<double>(n_baro));
  return res;
}

}  // namespace qsim
