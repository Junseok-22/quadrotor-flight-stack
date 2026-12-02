#include "qsim/failures.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "qsim/min_snap.hpp"
#include "qsim/trajectory.hpp"
#include "qsim/wind.hpp"

namespace qsim {

namespace {

RefFn reference(const std::string& trajectory, const Vec3& c) {
  if (trajectory == "hover") return hold(c);
  if (trajectory == "figure8") return figure8(c, 2.0, 1.0, 8.0);
  if (trajectory == "minsnap") return traj_ref(plan_figure8(c).to_qr_traj(), c);
  throw std::invalid_argument("trajectory must be hover, figure8 or minsnap");
}

double tilt_deg(const Quat& q) {
  return std::acos(std::clamp((q * Vec3::UnitZ()).z(), -1.0, 1.0)) * 180.0 / M_PI;
}

}  // namespace

std::vector<RotorFailureCase> rotor_failure_cases() {
  std::vector<RotorFailureCase> v;
  const char* names[4] = {"front-left", "front-right", "rear-right", "rear-left"};
  for (int i = 0; i < 4; ++i) {
    RotorFailureCase c;
    c.name = std::string("rotor ") + names[i] + " dead, hover";
    c.rotor = i;
    v.push_back(c);
  }
  RotorFailureCase half;
  half.name = "rotor rear-right at 50%, figure-8";
  half.rotor = 2;
  half.effectiveness = 0.5;
  half.figure8 = true;
  half.max_latency = 0.08;
  v.push_back(half);
  RotorFailureCase partial;
  partial.name = "rotor front-right at 70%, hover";
  partial.rotor = 1;
  partial.effectiveness = 0.7;
  partial.max_latency = 0.15;
  v.push_back(partial);
  return v;
}

RotorFailureResult run_rotor_failure(const RotorFailureCase& c, std::uint64_t seed, CsvLogger* log) {
  RotorFailureResult r;
  ClosedLoopConfig cfg;
  cfg.controller = Controller::Cascaded;
  cfg.seed = seed;  // full sensor noise
  ClosedLoop loop(cfg);
  const Vec3 center(0, 0, 10);
  loop.set_reference(reference(c.figure8 ? "figure8" : "hover", center));
  loop.start_on_reference();
  Environment env;
  const long n = std::lround((c.t_fail + 0.5) / 1e-3);
  for (long k = 0; k < n; ++k) {
    const double t = loop.time();
    if (t >= c.t_fail) env.rotor_effectiveness(c.rotor) = c.effectiveness;
    loop.step(env);
    const qr_fdi_t& f = loop.fdi();
    if (log && t >= c.t_fail - 0.3) {
      log->write({t - c.t_fail, f.shortfall[0], f.shortfall[1], f.shortfall[2], f.shortfall[3], double(f.failed)});
    }
    if (t < c.t_fail) {
      for (const float s : f.shortfall) r.peak_shortfall_before = std::max(r.peak_shortfall_before, double(s));
      if (f.failed >= 0) {
        r.passed = false;
        r.failure = "declared before the failure";
        r.identified = f.failed;
        return r;
      }
    } else if (f.failed >= 0) {
      r.identified = f.failed;
      r.latency = loop.time() - c.t_fail;
      break;
    }
  }
  if (r.identified < 0) {
    r.passed = false;
    r.failure = "not detected within 0.5 s";
  } else if (r.identified != c.rotor) {
    r.passed = false;
    r.failure = "wrong rotor: " + std::to_string(r.identified);
  } else if (r.latency > c.max_latency) {
    r.passed = false;
    r.failure = "late: " + std::to_string(r.latency) + " s";
  }
  return r;
}

std::vector<EstFailureCase> est_failure_cases() {
  std::vector<EstFailureCase> v;
  EstFailureCase out;
  out.name = "GPS outage 10 s, hover";
  out.outage_start = 20.0;
  out.outage_len = 10.0;
  out.max_total_err = 2.5;
  out.max_err_settled = 1.2;
  out.settled_from = 35.0;
  out.max_outage_nav_sigmas = 3.0;
  out.max_tilt_deg = 40.0;  // the return: the estimate moves up to ~2 m in a few fixes and the vehicle flies back
  v.push_back(out);
  EstFailureCase out8 = out;
  out8.name = "GPS outage 10 s, minimum-snap figure-8";
  out8.trajectory = "minsnap";
  v.push_back(out8);
  EstFailureCase lock;
  lock.name = "GPS outage 6 s with an accelerometer bias jump, hover";
  lock.outage_start = 20.0;
  lock.outage_len = 6.0;
  lock.bias_step = 0.4;
  lock.max_err_settled = 1.2;
  lock.settled_from = 32.0;
  lock.min_resets = 1;
  lock.max_resets = 3;  // the bias error isn't learned yet after the first: sometimes a second
  lock.max_tilt_deg = 46.0;  // flies back the 7 m the reset revealed, at the 45 deg tilt limit
  v.push_back(lock);
  EstFailureCase gust;
  gust.name = "8 m/s side gust, minimum-snap figure-8 on the EKF";
  gust.trajectory = "minsnap";
  gust.gust = 8.0;
  gust.max_total_err = 1.6;
  gust.max_tilt_deg = 40.0;
  v.push_back(gust);
  return v;
}

EstFailureResult run_est_failure(const EstFailureCase& c, std::uint64_t seed, CsvLogger* log) {
  EstFailureResult r;
  SensorParams sp;
  if (c.outage_len > 0) sp.gps.outages = {{c.outage_start, c.outage_start + c.outage_len}};
  if (c.bias_step != 0.0) {
    sp.imu.accel_bias_step_time = c.outage_start;
    sp.imu.accel_bias_step = Vec3(c.bias_step, 0, 0);
  }
  ClosedLoopConfig cfg;
  cfg.controller = Controller::Cascaded;
  cfg.seed = seed;
  cfg.estimate = true;
  cfg.sensors = sp;
  ClosedLoop loop(cfg);
  const Vec3 center(0, 0, 10);
  loop.set_reference(reference(c.trajectory, center));
  loop.start_on_reference();
  Gust g;
  g.t_start = 20.0;
  g.rise = 0.5;
  g.hold = 2.0;
  g.amplitude = Vec3(0, c.gust, 0);
  const long n = std::lround(c.duration / 1e-3);
  const double t_end_outage = c.outage_start + c.outage_len;
  bool outage_sampled = false, outage_started = false;
  Vec3 e0 = Vec3::Zero();
  double var0 = 0.0;
  for (long k = 0; k < n; ++k) {
    Environment env;
    env.wind_world = g.at(loop.time());
    loop.step(env);
    const double t = loop.time();
    const State& x = loop.state().body;
    const qr_ekf_t* f = loop.ekf();
    const double total = (x.p - loop.reference_at(t).p).norm();
    r.max_total_err = std::max(r.max_total_err, total);
    if (t >= c.settled_from) r.max_err_settled = std::max(r.max_err_settled, total);
    if (tilt_deg(x.q) > r.max_tilt_deg) {
      r.max_tilt_deg = tilt_deg(x.q);
      r.max_tilt_time = t;
    }
    const Vec3 pe(f->x.p[0], f->x.p[1], f->x.p[2]);
    const Vec3 e = x.p - (pe - loop.home_offset());  // navigation error, relative to home
    const double var = f->P[0] + f->P[QR_EKF_N + 1];  // horizontal position variance
    if (log && k % 10 == 0) {
      const Vec3 ref = loop.reference_at(t).p, est = pe - loop.home_offset();
      log->write({t, e.x(), e.y(), var, total, double(f->gps_resets), tilt_deg(x.q), x.p.x(), x.p.y(), est.x(),
                  est.y(), ref.x(), ref.y()});
    }
    // Dead reckoning: the drift during the outage against the uncertainty the filter added
    // over it (the error and variance at its start set aside).
    if (c.outage_len > 0 && !outage_started && t >= c.outage_start) {
      e0 = e;
      var0 = var;
      outage_started = true;
    }
    if (c.outage_len > 0 && !outage_sampled && t >= t_end_outage - 1e-3) {
      r.outage_nav_err = (e - e0).head<2>().norm();
      r.outage_nav_sigma = std::sqrt(std::max(var - var0, 1e-12));
      outage_sampled = true;
    }
  }
  r.resets = static_cast<int>(loop.ekf()->gps_resets);
  r.fdi_false_alarm = loop.fdi().failed >= 0;
  auto gate = [&](const char* what, double v, double lim) {
    if (!(v <= lim)) r.failures.push_back(std::string(what) + " " + std::to_string(v) + " > " + std::to_string(lim));
  };
  gate("max_total_err", r.max_total_err, c.max_total_err);
  gate("max_err_settled", r.max_err_settled, c.max_err_settled);
  gate("max_tilt_deg", r.max_tilt_deg, c.max_tilt_deg);
  if (c.outage_len > 0 && r.outage_nav_sigma > 0) {
    gate("outage_nav_err/sigma", r.outage_nav_err / r.outage_nav_sigma, c.max_outage_nav_sigmas);
  }
  if (r.resets < c.min_resets || r.resets > c.max_resets) {
    r.failures.push_back("GPS resets " + std::to_string(r.resets));
  }
  if (r.fdi_false_alarm) r.failures.push_back("false rotor-failure alarm");
  r.passed = r.failures.empty();
  return r;
}

}  // namespace qsim
