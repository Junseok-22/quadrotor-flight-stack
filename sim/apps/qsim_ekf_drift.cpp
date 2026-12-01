// Error-state EKF, prediction only: how far IMU dead reckoning drifts, and whether the
// filter's covariance predicts it. One truth flight (cascaded C controller), then
// --runs independent IMU noise realizations, each driving its own filter.
//   qsim_ekf_drift [--trajectory hover|figure8] [--duration S] [--runs N] [--csv out.csv]
//                  [--gyro-bias RAD_S] [--accel-bias M_S2]   (turn-on bias 1-sigma; default the IMU model's)
// The CI gate is sim/test/test_ekf_propagation.cpp; this is the full study behind
// docs/ekf.md and its plot.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "qsim/csv_logger.hpp"
#include "qsim/ekf_drift.hpp"

using namespace qsim;

int main(int argc, char** argv) {
  DriftConfig cfg;
  std::string csv;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) { std::fprintf(stderr, "%s needs a value\n", a.c_str()); std::exit(2); }
      return argv[++i];
    };
    if (a == "--trajectory") cfg.trajectory = next();
    else if (a == "--duration") cfg.duration = std::stod(next());
    else if (a == "--runs") cfg.runs = std::stoi(next());
    else if (a == "--csv") csv = next();
    else if (a == "--gyro-bias") cfg.imu.gyro_bias_initial = std::stod(next());    // turn-on, 1 sigma [rad/s]
    else if (a == "--accel-bias") cfg.imu.accel_bias_initial = std::stod(next());  // [m/s^2]
    else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
  }

  const DriftResult r = run_ekf_drift(cfg);
  if (!csv.empty()) {
    CsvLogger log(csv, {"t", "pos_h_rms", "pos_h_sigma", "pos_h_closed_form", "pos_v_rms", "pos_v_sigma",
                        "pos_v_closed_form", "vel_rms", "vel_sigma", "tilt_rms", "tilt_sigma", "yaw_rms",
                        "yaw_sigma", "anees", "anees_lo", "anees_hi", "anees_pos", "anees_vel", "anees_att",
                        "block_lo", "block_hi", "p_float_rel_err"});
    for (const auto& p : r.points) {
      log.write({p.t, p.pos_h_rms, p.pos_h_sigma, p.pos_h_closed_form, p.pos_v_rms, p.pos_v_sigma,
               p.pos_v_closed_form, p.vel_rms, p.vel_sigma, p.tilt_rms, p.tilt_sigma, p.yaw_rms, p.yaw_sigma,
               p.anees, r.anees_lo, r.anees_hi, p.anees_pos, p.anees_vel, p.anees_att, r.block_lo, r.block_hi,
               p.p_float_rel_err});
    }
  }

  constexpr double deg = 180.0 / M_PI;
  std::printf("ekf drift: %s, %d IMU realizations, prediction only (no measurement updates)\n",
              cfg.trajectory.c_str(), cfg.runs);
  std::printf("| t [s] | horiz. pos RMS / sigma [m] | vert. pos RMS / sigma [m] | vel RMS / sigma [m/s] | tilt RMS / sigma [deg] | yaw RMS / sigma [deg] | ANEES (15) | ANEES p / v / att (3 each) | float P vs double |\n");
  std::printf("|---|---|---|---|---|---|---|---|---|\n");
  for (const auto& p : r.points) {
    const double t = p.t;
    if (!(std::abs(t - 1) < 1e-6 || std::abs(t - 5) < 1e-6 || std::abs(t - 10) < 1e-6 ||
          std::abs(t - 20) < 1e-6 || std::abs(t - 30) < 1e-6 || &p == &r.points.back()))
      continue;
    std::printf("| %.0f | %.3f / %.3f | %.3f / %.3f | %.3f / %.3f | %.3f / %.3f | %.3f / %.3f | %.1f | %.2f / %.2f / %.2f | %.1e |\n", t,
                p.pos_h_rms, p.pos_h_sigma, p.pos_v_rms, p.pos_v_sigma, p.vel_rms, p.vel_sigma,
                p.tilt_rms * deg, p.tilt_sigma * deg, p.yaw_rms * deg, p.yaw_sigma * deg, p.anees, p.anees_pos, p.anees_vel, p.anees_att,
                p.p_float_rel_err);
  }
  const DriftPoint& e = r.points.back();
  if (cfg.trajectory == "hover") {
    std::printf("closed form at %.0f s (hover): horizontal %.3f m, vertical %.3f m\n", e.t, e.pos_h_closed_form,
                e.pos_v_closed_form);
  }
  std::printf("ANEES 95%% band [%.2f, %.2f] for %d runs: inside at %.0f%% of the recorded times\n", r.anees_lo,
              r.anees_hi, cfg.runs, 100.0 * r.in_band_fraction);
  std::printf("block ANEES 95%% band [%.2f, %.2f]: all three inside at %.0f%% of the recorded times\n", r.block_lo,
              r.block_hi, 100.0 * r.blocks_in_band_fraction);
  std::printf("float covariance vs double reference: max relative difference %.1e\n", r.p_float_rel_err_max);

  return 0;
}
