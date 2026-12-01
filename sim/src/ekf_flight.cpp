#include "qsim/ekf_flight.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "qsim/ekf_drift.hpp"
#include "qsim/min_snap.hpp"
#include "qsim/quat.hpp"
#include "qsim/trajectory.hpp"

namespace qsim {

namespace {

RefFn reference(const std::string& trajectory) {
  const Vec3 c(0, 0, 10);
  if (trajectory == "hover") return hold(c);
  if (trajectory == "figure8") return figure8(c, 2.0, 1.0, 8.0);
  if (trajectory == "minsnap") return traj_ref(plan_figure8(c).to_qr_traj(), c);  // through 8 waypoints
  throw std::invalid_argument("trajectory must be hover, figure8 or minsnap");
}

ClosedLoop make_loop(const std::string& trajectory, std::uint64_t seed, bool estimate) {
  ClosedLoopConfig c;
  c.controller = Controller::Cascaded;
  c.seed = seed;
  c.estimate = estimate;
  ClosedLoop loop(c);
  loop.set_reference(reference(trajectory));
  loop.start_on_reference();
  return loop;
}

}  // namespace

EstFlightResult run_estimated_flight(const EstFlightConfig& cfg) {
  const auto n = static_cast<std::size_t>(std::lround(cfg.duration / 1e-3));
  const auto every = static_cast<std::size_t>(std::lround(cfg.record_every / 1e-3));
  constexpr int N = QR_EKF_N;
  EstFlightResult r{};
  double c_h = 0, c_v = 0, n_h = 0, n_v = 0, r_h = 0, r_v = 0, t_h = 0, t_v = 0, b_h = 0, b_v = 0, n_vel = 0, n_tilt = 0, n_yaw = 0;
  double nees_sum = 0;
  std::uint64_t scored = 0, nees_n = 0;
  for (int s = 0; s < cfg.seeds; ++s) {
    const std::uint64_t seed = cfg.first_seed + static_cast<std::uint64_t>(s);
    ClosedLoop est = make_loop(cfg.trajectory, seed, true);
    ClosedLoop tru = make_loop(cfg.trajectory, seed, false);
    for (std::size_t k = 0; k <= n; ++k) {
      const double t = est.time();
      est.step();
      tru.step();
      const qr_ekf_t* f = est.ekf();
      const State& x = est.state().body;
      const Vec3 ref = est.reference_at(est.time()).p;
      const Vec3 pe(f->x.p[0], f->x.p[1], f->x.p[2]);
      const Vec3 off = est.home_offset();
      // control: against the reference as flown (relative to home); navigation absolute,
      // and relative to home (the start-up drift removed); total: truth vs world reference.
      const Vec3 control = pe - (ref + off), nav = x.p - pe, nav_rel = x.p - (pe - off), total = x.p - ref;
      const Vec3 base = tru.state().body.p - tru.reference_at(tru.time()).p;
      const Quat qe(f->x.q[0], f->x.q[1], f->x.q[2], f->x.q[3]);
      const Vec3 dth = quat::log(qe.conjugate() * x.q);
      const double tilt = std::acos(std::clamp(x.q.toRotationMatrix()(2, 2), -1.0, 1.0)) * 180.0 / M_PI;
      r.max_tilt_deg = std::max(r.max_tilt_deg, tilt);
      r.total_max = std::max(r.total_max, t >= cfg.score_from ? total.norm() : 0.0);

      double nees = 0.0;
      if (k % every == 0) {
        Eigen::Matrix<double, 15, 1> dx;
        dx.segment<3>(QR_EKF_P) = nav;
        dx.segment<3>(QR_EKF_V) = x.v - Vec3(f->x.v[0], f->x.v[1], f->x.v[2]);
        dx.segment<3>(QR_EKF_TH) = dth;
        const auto& imu = est.sensors().imu();
        dx.segment<3>(QR_EKF_BA) = imu.accel_bias() - Vec3(f->x.ba[0], f->x.ba[1], f->x.ba[2]);
        dx.segment<3>(QR_EKF_BG) = imu.gyro_bias() - Vec3(f->x.bg[0], f->x.bg[1], f->x.bg[2]);
        Eigen::Matrix<double, 15, 15> P;
        for (int i = 0; i < 15; ++i)
          for (int j = 0; j < 15; ++j) P(i, j) = f->P[i * N + j];
        nees = dx.dot(P.ldlt().solve(dx));
        if (t >= cfg.score_from) {
          nees_sum += nees;
          ++nees_n;
        }
        if (s == 0) r.first_seed_trace.push_back({t, x.p, pe, ref, tru.state().body.p, off, nees});
      }
      if (t < cfg.score_from) continue;
      ++scored;
      c_h += control.head<2>().squaredNorm();
      c_v += control.z() * control.z();
      n_h += nav.head<2>().squaredNorm();
      n_v += nav.z() * nav.z();
      r_h += nav_rel.head<2>().squaredNorm();
      r_v += nav_rel.z() * nav_rel.z();
      t_h += total.head<2>().squaredNorm();
      t_v += total.z() * total.z();
      b_h += base.head<2>().squaredNorm();
      b_v += base.z() * base.z();
      n_vel += (x.v - Vec3(f->x.v[0], f->x.v[1], f->x.v[2])).squaredNorm();
      n_tilt += dth.head<2>().squaredNorm();
      n_yaw += dth.z() * dth.z();
    }
  }
  const double m = static_cast<double>(scored);
  r.control_rms_h = std::sqrt(c_h / m);
  r.control_rms_v = std::sqrt(c_v / m);
  r.nav_rms_h = std::sqrt(n_h / m);
  r.nav_rms_v = std::sqrt(n_v / m);
  r.nav_rel_rms_h = std::sqrt(r_h / m);
  r.nav_rel_rms_v = std::sqrt(r_v / m);
  r.total_rms_h = std::sqrt(t_h / m);
  r.total_rms_v = std::sqrt(t_v / m);
  r.truth_fb_rms_h = std::sqrt(b_h / m);
  r.truth_fb_rms_v = std::sqrt(b_v / m);
  r.nav_vel_rms = std::sqrt(n_vel / m);
  r.nav_tilt_rms = std::sqrt(n_tilt / m);
  r.nav_yaw_rms = std::sqrt(n_yaw / m);
  // Samples 20 ms apart within one flight are correlated, so this band (for one sample per
  // seed) is the honest one for the average over seeds; the time average only narrows it.
  r.mean_anees = nees_sum / static_cast<double>(nees_n);
  r.anees_lo = chi2_quantile(15.0 * cfg.seeds, -1.959964) / cfg.seeds;
  r.anees_hi = chi2_quantile(15.0 * cfg.seeds, 1.959964) / cfg.seeds;
  return r;
}

}  // namespace qsim
