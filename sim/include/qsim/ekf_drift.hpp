#pragma once
// Prediction-only consistency of the error-state EKF (estimation/qr_ekf): one truth
// flight, then many independent realizations of the IMU model (white noise, turn-on
// biases, bias random walks) each driving its own filter from the true initial state.
// With no measurement updates the error must drift exactly as the filter's covariance
// says it will: ensemble RMS error ~ filter sigma, and NEES ~ chi-square(15).
#include <cstdint>
#include <string>
#include <vector>

#include "qsim/closed_loop.hpp"

namespace qsim {

struct DriftConfig {
  std::string trajectory = "hover";  // hover | figure8
  double duration = 30.0;            // [s]
  int runs = 100;                    // IMU noise realizations
  std::uint64_t first_seed = 1000;
  double record_every = 0.1;         // [s]
  ImuParams imu;                     // the sensor flown; the filter is tuned to it
};

// One time point, ensemble statistics over the runs.
struct DriftPoint {
  double t;
  // Ensemble RMS error and the filter's own sigma (RMS over runs of sqrt(P block trace)).
  double pos_h_rms, pos_h_sigma;  // horizontal position [m]
  double pos_v_rms, pos_v_sigma;  // vertical position [m]
  double vel_rms, vel_sigma;      // velocity, 3D [m/s]
  double tilt_rms, tilt_sigma;    // roll/pitch error (body x, y) [rad]
  double yaw_rms, yaw_sigma;      // heading error (body z) [rad]
  double anees;                   // average NEES over the runs, all 15 states, against the
                                  // double-precision reference covariance
  double anees_pos, anees_vel, anees_att;  // per 3-state block, the float filter's own P
  double p_float_rel_err;         // max over runs and diagonal of |P_float - P_double| / P_double
  double pos_h_closed_form;       // hover: closed-form RMS from the IMU parameters [m]
  double pos_v_closed_form;       // [m]
};

struct DriftResult {
  std::vector<DriftPoint> points;
  double anees_lo, anees_hi;      // two-sided 95% band of the ANEES for `runs` runs
  double in_band_fraction;        // share of time points (t > 0) with ANEES in the band
  double block_lo, block_hi;      // the same for a 3-state block
  double blocks_in_band_fraction; // share of time points with all three blocks in band
  double p_float_rel_err_max = 0.0;
};

DriftResult run_ekf_drift(const DriftConfig& cfg);

// The truth flight both studies use: the cascaded C controller on ideal sensors, so the
// trajectory is the same for every sensor realization. One Truth per 1 ms tick.
std::vector<Truth> fly_truth(const std::string& trajectory, double duration);

// Upper quantile of chi-square(k) at standard-normal quantile z (Wilson-Hilferty).
double chi2_quantile(double k, double z);

// Closed-form per-axis position variance for a level, hovering vehicle (docs/ekf.md).
double hover_horizontal_variance(const ImuParams& p, double t, double gravity);
double hover_vertical_variance(const ImuParams& p, double t);

}  // namespace qsim
