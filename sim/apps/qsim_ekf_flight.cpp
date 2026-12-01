// Flight on the estimated state: the cascaded C controller flies on the error-state EKF,
// which runs on the full sensor models; the same seeds flown on the true state are the
// baseline. Errors split into control (estimate vs reference), navigation (truth vs
// estimate) and total (truth vs reference).
//   qsim_ekf_flight [--trajectory hover|figure8|minsnap] [--duration S] [--seeds N] [--csv trace.csv]
// --csv writes the first seed's trace (truth, estimate, reference, truth-fed flight).
// The CI gate is sim/test/test_ekf_flight.cpp.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "qsim/csv_logger.hpp"
#include "qsim/ekf_flight.hpp"

using namespace qsim;

int main(int argc, char** argv) {
  EstFlightConfig cfg;
  std::string csv;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) { std::fprintf(stderr, "%s needs a value\n", a.c_str()); std::exit(2); }
      return argv[++i];
    };
    if (a == "--trajectory") cfg.trajectory = next();
    else if (a == "--duration") cfg.duration = std::stod(next());
    else if (a == "--seeds") cfg.seeds = std::stoi(next());
    else if (a == "--csv") csv = next();
    else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
  }
  const EstFlightResult r = run_estimated_flight(cfg);
  if (!csv.empty()) {
    CsvLogger log(csv, {"t", "x", "y", "z", "est_x", "est_y", "est_z", "ref_x", "ref_y", "ref_z", "tfb_x",
                        "tfb_y", "tfb_z", "home_dx", "home_dy", "home_dz", "nees"});
    for (const auto& s : r.first_seed_trace) {
      log.write({s.t, s.truth.x(), s.truth.y(), s.truth.z(), s.est.x(), s.est.y(), s.est.z(), s.ref.x(), s.ref.y(),
                 s.ref.z(), s.truth_on_truth.x(), s.truth_on_truth.y(), s.truth_on_truth.z(), s.home_offset.x(),
                 s.home_offset.y(), s.home_offset.z(), s.nees});
    }
  }
  constexpr double deg = 180.0 / M_PI;
  std::printf("estimated flight: %s, %.0f s, %d seeds, cascaded controller on the EKF (scored from %.0f s)\n",
              cfg.trajectory.c_str(), cfg.duration, cfg.seeds, cfg.score_from);
  std::printf("| Error, RMS | Horizontal | Vertical |\n|---|---|---|\n");
  std::printf("| Control: estimate vs reference | %.3f m | %.3f m |\n", r.control_rms_h, r.control_rms_v);
  std::printf("| Navigation, relative to home: truth vs estimate | %.3f m | %.3f m |\n", r.nav_rel_rms_h,
              r.nav_rel_rms_v);
  std::printf("| Navigation, absolute (includes the GPS drift at start-up) | %.3f m | %.3f m |\n", r.nav_rms_h,
              r.nav_rms_v);
  std::printf("| Total: truth vs reference (relative to the launch point) | %.3f m | %.3f m |\n", r.total_rms_h,
              r.total_rms_v);
  std::printf("| Baseline: same flights on the true state | %.3f m | %.3f m |\n", r.truth_fb_rms_h, r.truth_fb_rms_v);
  std::printf("navigation: velocity %.3f m/s, tilt %.2f deg, yaw %.2f deg; total max %.3f m; max tilt %.1f deg\n",
              r.nav_vel_rms, r.nav_tilt_rms * deg, r.nav_yaw_rms * deg, r.total_max, r.max_tilt_deg);
  std::printf("closed-loop ANEES (15 vehicle states) %.2f, band for %d seeds [%.2f, %.2f]\n", r.mean_anees, cfg.seeds,
              r.anees_lo, r.anees_hi);
  return 0;
}
