#pragma once
// Flight on the estimated state: the cascaded C controller flies on the error-state
// EKF's estimate (ClosedLoopConfig::estimate), the filter running on the full sensor
// models. Over several seeds, the error splits into
//   control     estimate vs reference  (how well the controller follows its own belief;
//               the reference is flown relative to home, see ClosedLoopConfig::estimate)
//   navigation  truth vs estimate      (how wrong the belief is: absolute, and relative
//               to home, i.e. without the GPS drift at start-up)
//   total       truth vs reference     (what an observer sees)
// and the same seeds flown on the true state give the baseline.
#include <cstdint>
#include <string>
#include <vector>

#include "qsim/closed_loop.hpp"

namespace qsim {

struct EstFlightConfig {
  std::string trajectory = "figure8";  // hover | figure8 (analytic) | minsnap (planned, 8 waypoints)
  double duration = 60.0;              // [s]
  int seeds = 20;
  std::uint64_t first_seed = 1;
  double score_from = 10.0;            // metrics window starts here [s]
  double record_every = 0.02;          // CSV / NEES sampling [s]
};

struct EstFlightSample {  // one seed, one time (for plots)
  double t;
  Vec3 truth, est, ref, truth_on_truth;  // the last: the same seed flown on the true state
  Vec3 home_offset;                       // home estimate - launch point
  double nees;                            // 15 vehicle states
};

struct EstFlightResult {
  // RMS over seeds and the window; max over everything.
  double control_rms_h, control_rms_v;     // [m]
  double nav_rms_h, nav_rms_v;             // absolute [m]
  double nav_rel_rms_h, nav_rel_rms_v;     // relative to home [m]
  double total_rms_h, total_rms_v, total_max;  // [m]
  double truth_fb_rms_h, truth_fb_rms_v;   // the same flights on the true state [m]
  double nav_vel_rms;                      // [m/s]
  double nav_tilt_rms, nav_yaw_rms;        // [rad]
  double max_tilt_deg;
  double mean_anees, anees_lo, anees_hi;   // 15 vehicle states, over seeds and window
  std::vector<EstFlightSample> first_seed_trace;
};

EstFlightResult run_estimated_flight(const EstFlightConfig& cfg);

}  // namespace qsim
