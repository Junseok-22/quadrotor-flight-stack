#pragma once
// The full error-state EKF (estimation/qr_ekf) against the simulator's sensor models:
// one truth flight, then many independent sensor realizations (IMU, GPS, barometer,
// magnetometer), each driving its own filter. Accuracy (RMSE) and consistency (NEES).
#include <cstdint>
#include <string>
#include <vector>

#include "qr_ekf.h"
#include "qsim/closed_loop.hpp"

namespace qsim {

struct EkfRunConfig {
  std::string trajectory = "figure8";  // hover | figure8
  double duration = 60.0;              // [s]
  int runs = 50;                       // sensor realizations
  std::uint64_t first_seed = 2000;
  double record_every = 0.1;           // [s]
  double score_from = 10.0;            // RMSE window starts here (after convergence) [s]
  SensorParams sensors;                // the sensors flown; the filter is tuned to them
  // false: the filter treats the GPS and barometer errors as white, with their total
  // variance (the ablation: what modelling the slow drifts buys)
  bool model_drifts = true;
  float gate_sigma = 5.0f;
};

qr_ekf_params_t ekf_params_for(const SensorParams& s, bool model_drifts, float gate_sigma);

struct EkfPoint {
  double t;
  // Ensemble RMS error and the filter's sigma (RMS over runs of sqrt(P block trace)).
  double pos_h_rms, pos_h_sigma, pos_v_rms, pos_v_sigma;  // [m]
  double vel_rms, vel_sigma;                              // 3D [m/s]
  double tilt_rms, tilt_sigma, yaw_rms, yaw_sigma;        // [rad]
  double ba_rms, ba_sigma;                                // 3D [m/s^2]
  double bg_rms, bg_sigma;                                // 3D [rad/s]
  double anees_vehicle;  // average NEES of the 15 vehicle states (pos, vel, att, biases)
  double anees_full;     // all 19 (with the GPS and barometer drifts); = vehicle when not modelled
  double anees_pos, anees_vel, anees_att;  // per 3-state block
};

struct EkfRunResult {
  std::vector<EkfPoint> points;
  double band15_lo, band15_hi, band19_lo, band19_hi, band3_lo, band3_hi;  // 95% ANEES bands
  double vehicle_in_band, full_in_band, blocks_in_band;  // share of recorded times (t > 0) inside
  // RMSE over all runs and recorded times from score_from on.
  double rmse_pos_h, rmse_pos_v, rmse_vel, rmse_tilt, rmse_yaw, rmse_ba, rmse_bg;
  double gps_rmse_h, gps_rmse_v;  // the raw GPS fixes against the truth, for comparison
  double baro_rmse;               // raw barometer altitude
  double mean_anees_vehicle, mean_anees_full;  // time average over the window
  std::uint64_t fused = 0, rejected = 0;       // measurement components, all runs
};

EkfRunResult run_ekf(const EkfRunConfig& cfg);

}  // namespace qsim
