#pragma once
// Failure scenarios, each with pass/fail limits (sim/test/test_failures.cpp gates them in
// CI; qsim_failures prints the table):
//   rotor failures  a rotor loses all or part of its thrust in flight: the detector
//                   (control/qr_fdi) must name the right rotor, quickly, and never before
//   GPS outage      no fixes for 10 s while flying on the EKF: dead reckoning must stay
//                   within its own uncertainty, and the returning fixes be taken back
//   GPS lock-out    an accelerometer bias jump during an outage: the returning fixes are
//                   gated out, and the filter must recover (reset) instead of locking out
//   gust            an 8 m/s side gust while flying the figure-8 on the EKF
// False alarms: the detector also runs through every standard scenario (scenario.hpp),
// where it must stay quiet.
#include <cstdint>
#include <string>
#include <vector>

#include "qsim/closed_loop.hpp"
#include "qsim/csv_logger.hpp"

namespace qsim {

struct RotorFailureCase {
  std::string name;
  int rotor = 0;               // 0 FL, 1 FR, 2 RR, 3 RL
  double effectiveness = 0.0;  // thrust left: 0 = dead
  double t_fail = 10.0;        // [s]
  bool figure8 = false;        // else hover
  double max_latency = 0.05;   // detection within [s]
};

struct RotorFailureResult {
  bool passed = true;
  std::string failure;
  int identified = -1;
  double latency = 0.0;  // [s] after the failure
  double peak_shortfall_before = 0.0;  // the detector's largest estimate while healthy [N]
};

struct EstFailureCase {
  std::string name;
  std::string trajectory = "hover";  // hover | figure8 | minsnap
  double duration = 60.0;
  double outage_start = 0.0, outage_len = 0.0;  // GPS outage [s]
  double bias_step = 0.0;                       // accelerometer bias jump at outage start [m/s^2], x
  double gust = 0.0;                            // side gust [m/s], 1-cosine, at 20 s
  // Limits.
  double max_total_err = 1e9;       // truth vs reference, from the launch point [m]
  double max_err_settled = 1e9;     // the same, from `settled_from` on [m]
  double settled_from = 0.0;        // [s]
  double max_outage_nav_sigmas = 1e9;  // drift over an outage / the spread the filter added over it
  int min_resets = 0, max_resets = 0;  // GPS lock-out resets
  double max_tilt_deg = 30.0;
};

struct EstFailureResult {
  bool passed = true;
  std::vector<std::string> failures;
  double max_total_err = 0.0, max_err_settled = 0.0;
  double outage_nav_err = 0.0, outage_nav_sigma = 0.0;  // horizontal drift over the outage, and its predicted 1-sigma
  int resets = 0;
  double max_tilt_deg = 0.0, max_tilt_time = 0.0;
  bool fdi_false_alarm = false;
};

std::vector<RotorFailureCase> rotor_failure_cases();
std::vector<EstFailureCase> est_failure_cases();
// With a logger: the detector's shortfall estimates per rotor (from 0.3 s before the
// failure), or the navigation error and the filter's sigma (every 10 ms).
RotorFailureResult run_rotor_failure(const RotorFailureCase& c, std::uint64_t seed = 1, CsvLogger* log = nullptr);
EstFailureResult run_est_failure(const EstFailureCase& c, std::uint64_t seed = 1, CsvLogger* log = nullptr);

}  // namespace qsim
