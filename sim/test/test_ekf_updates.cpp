// The full error-state EKF (IMU + GPS + barometer + magnetometer) against the
// simulator's sensor models, Monte Carlo: accurate, and consistent (NEES within its
// 95% band). 20 sensor realizations over 30 s per case; qsim_ekf_run runs the larger study.
#include <gtest/gtest.h>

#include <cmath>

#include "qsim/ekf_run.hpp"

using namespace qsim;

namespace {

constexpr double kDeg = M_PI / 180.0;

EkfRunResult study(const std::string& trajectory, bool model_drifts = true) {
  EkfRunConfig cfg;
  cfg.trajectory = trajectory;
  cfg.duration = 30.0;
  cfg.runs = 20;
  cfg.model_drifts = model_drifts;
  return run_ekf(cfg);
}

void expect_consistent(const EkfRunResult& r) {
  EXPECT_GE(r.full_in_band, 0.85) << "ANEES (19) band [" << r.band19_lo << ", " << r.band19_hi << "], mean "
                                  << r.mean_anees_full;
  EXPECT_GE(r.vehicle_in_band, 0.85) << "ANEES (15) mean " << r.mean_anees_vehicle;
  EXPECT_GE(r.blocks_in_band, 0.80);
  EXPECT_LE(r.rejected, 10u) << "the gate should almost never fire on in-model noise";
}

}  // namespace

TEST(EkfUpdates, Figure8AccurateAndConsistent) {
  const EkfRunResult r = study("figure8");
  expect_consistent(r);
  EXPECT_LT(r.rmse_pos_h, 0.8 * r.gps_rmse_h) << "better than the raw GPS";
  EXPECT_LT(r.rmse_pos_v, 0.25 * r.gps_rmse_v) << "the barometer carries altitude";
  EXPECT_LT(r.rmse_vel, 0.05);
  EXPECT_LT(r.rmse_tilt, 0.3 * kDeg);
  EXPECT_LT(r.rmse_yaw, 0.5 * kDeg);
  EXPECT_LT(r.rmse_bg, 0.05 * kDeg) << "gyro bias estimated (turn-on spread 0.29 deg/s)";
  EXPECT_LT(r.rmse_ba, 0.04) << "accelerometer bias estimated (turn-on spread 0.087 m/s^2, 3D)";
}

// In a hover the horizontal accelerometer bias and the tilt are not separable (both look
// like a level-ish specific force), so they stay uncertain: the filter must say so.
TEST(EkfUpdates, HoverConsistent) {
  const EkfRunResult r = study("hover");
  expect_consistent(r);
  EXPECT_LT(r.rmse_vel, 0.05);
  EXPECT_LT(r.rmse_tilt, 1.0 * kDeg);
}

// The ablation: the GPS and barometer errors treated as white noise of the same total
// variance. Repeated fixes then look independent, and the filter grows overconfident.
TEST(EkfUpdates, WhiteNoiseDriftModelIsOverconfident) {
  const EkfRunResult r = study("figure8", false);
  EXPECT_GT(r.mean_anees_vehicle, 5.0 * r.band15_hi);
}
