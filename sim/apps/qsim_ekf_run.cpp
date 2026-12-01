// The full error-state EKF (IMU + GPS + barometer + magnetometer) against the simulator's
// sensor models, Monte Carlo over sensor realizations: accuracy and consistency.
//   qsim_ekf_run [--trajectory hover|figure8] [--duration S] [--runs N] [--csv out.csv]
//                [--white-drifts]   (ablation: treat the GPS / barometer drifts as white noise)
// The CI gate is sim/test/test_ekf_updates.cpp.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "qsim/csv_logger.hpp"
#include "qsim/ekf_run.hpp"

using namespace qsim;

int main(int argc, char** argv) {
  EkfRunConfig cfg;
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
    else if (a == "--white-drifts") cfg.model_drifts = false;
    else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
  }

  const EkfRunResult r = run_ekf(cfg);
  if (!csv.empty()) {
    CsvLogger log(csv, {"t", "pos_h_rms", "pos_h_sigma", "pos_v_rms", "pos_v_sigma", "vel_rms", "vel_sigma",
                        "tilt_rms", "tilt_sigma", "yaw_rms", "yaw_sigma", "ba_rms", "ba_sigma", "bg_rms",
                        "bg_sigma", "anees_vehicle", "anees_full", "anees_pos", "anees_vel", "anees_att",
                        "band15_lo", "band15_hi", "band19_lo", "band19_hi", "band3_lo", "band3_hi"});
    for (const auto& p : r.points) {
      log.write({p.t, p.pos_h_rms, p.pos_h_sigma, p.pos_v_rms, p.pos_v_sigma, p.vel_rms, p.vel_sigma, p.tilt_rms,
                 p.tilt_sigma, p.yaw_rms, p.yaw_sigma, p.ba_rms, p.ba_sigma, p.bg_rms, p.bg_sigma, p.anees_vehicle,
                 p.anees_full, p.anees_pos, p.anees_vel, p.anees_att, r.band15_lo, r.band15_hi, r.band19_lo,
                 r.band19_hi, r.band3_lo, r.band3_hi});
    }
  }

  constexpr double deg = 180.0 / M_PI;
  std::printf("ekf: %s, %.0f s, %d sensor realizations, %s\n", cfg.trajectory.c_str(), cfg.duration, cfg.runs,
              cfg.model_drifts ? "GPS and barometer drifts modelled (19 states)"
                               : "GPS and barometer drifts treated as white noise (ablation)");
  std::printf("| t [s] | horiz. pos RMS / sigma [m] | vert. pos [m] | vel [m/s] | tilt [deg] | yaw [deg] | accel bias [m/s^2] | gyro bias [deg/s] | ANEES 15 / %d |\n",
              cfg.model_drifts ? 19 : 15);
  std::printf("|---|---|---|---|---|---|---|---|---|\n");
  for (const auto& p : r.points) {
    const double t = p.t;
    bool show = false;
    for (double s : {0.0, 1.0, 5.0, 10.0, 30.0, 60.0, 120.0}) show |= std::abs(t - s) < 1e-6;
    if (!show && &p != &r.points.back()) continue;
    std::printf("| %.0f | %.3f / %.3f | %.3f / %.3f | %.3f / %.3f | %.2f / %.2f | %.2f / %.2f | %.4f / %.4f | %.3f / %.3f | %.1f / %.1f |\n",
                t, p.pos_h_rms, p.pos_h_sigma, p.pos_v_rms, p.pos_v_sigma, p.vel_rms, p.vel_sigma, p.tilt_rms * deg,
                p.tilt_sigma * deg, p.yaw_rms * deg, p.yaw_sigma * deg, p.ba_rms, p.ba_sigma, p.bg_rms * deg,
                p.bg_sigma * deg, p.anees_vehicle, p.anees_full);
  }
  std::printf("RMSE from %.0f s: position %.3f m horizontal, %.3f m vertical (raw GPS %.3f / %.3f m, raw baro %.3f m); "
              "velocity %.3f m/s; tilt %.2f deg; yaw %.2f deg; accel bias %.4f m/s^2; gyro bias %.3f deg/s\n",
              cfg.score_from, r.rmse_pos_h, r.rmse_pos_v, r.gps_rmse_h, r.gps_rmse_v, r.baro_rmse, r.rmse_vel,
              r.rmse_tilt * deg, r.rmse_yaw * deg, r.rmse_ba, r.rmse_bg * deg);
  std::printf("ANEES, mean from %.0f s: vehicle (15) %.2f, band [%.2f, %.2f], inside at %.0f%% of times; "
              "all states %.2f, band [%.2f, %.2f], inside at %.0f%%; 3-state blocks all inside at %.0f%%\n",
              cfg.score_from, r.mean_anees_vehicle, r.band15_lo, r.band15_hi, 100 * r.vehicle_in_band,
              r.mean_anees_full, r.band19_lo, r.band19_hi, 100 * r.full_in_band, 100 * r.blocks_in_band);
  std::printf("measurement components fused %llu, rejected by the 5-sigma gate %llu\n",
              static_cast<unsigned long long>(r.fused), static_cast<unsigned long long>(r.rejected));
  return 0;
}
