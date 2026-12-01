// The error-state EKF's prediction against the simulator's IMU model (Monte Carlo):
// with no measurement updates the estimate drifts, and the covariance has to say by how
// much. 40 IMU realizations over 10 s per case; qsim_ekf_drift runs the larger study.
//
// Two regimes (docs/ekf.md):
//  - the IMU model's own turn-on gyro bias (0.005 rad/s) tilts the estimate by ~4 deg in
//    10 s. Error vs sigma and the 3-state block NEES (position, velocity, attitude) hold;
//    the full 15-state NEES does not, because without updates the covariance has nearly
//    singular directions (position ~ g bg t^3 / 6) that second-order errors fill first.
//  - with a 10x smaller gyro bias (tilt error < 0.5 deg) the linearization holds and the
//    full 15-state NEES is consistent too.
#include <gtest/gtest.h>

#include "qsim/ekf_drift.hpp"

using namespace qsim;

namespace {

DriftResult study(const std::string& trajectory, double gyro_bias = ImuParams{}.gyro_bias_initial) {
  DriftConfig cfg;
  cfg.trajectory = trajectory;
  cfg.duration = 10.0;
  cfg.runs = 40;
  cfg.imu.gyro_bias_initial = gyro_bias;
  return run_ekf_drift(cfg);
}

void expect_error_matches_sigma(const DriftResult& r) {
  const DriftPoint& e = r.points.back();
  EXPECT_NEAR(e.pos_h_rms / e.pos_h_sigma, 1.0, 0.25);
  EXPECT_NEAR(e.pos_v_rms / e.pos_v_sigma, 1.0, 0.25);
  EXPECT_NEAR(e.vel_rms / e.vel_sigma, 1.0, 0.25);
  EXPECT_NEAR(e.tilt_rms / e.tilt_sigma, 1.0, 0.25);
  EXPECT_NEAR(e.yaw_rms / e.yaw_sigma, 1.0, 0.25);
  EXPECT_GE(r.blocks_in_band_fraction, 0.85) << "block ANEES band [" << r.block_lo << ", " << r.block_hi << "]";
  EXPECT_LT(r.p_float_rel_err_max, 1e-3) << "float covariance strays from the double reference";
}

}  // namespace

TEST(EkfPropagation, HoverDriftMatchesCovarianceAndClosedForm) {
  const DriftResult r = study("hover");
  expect_error_matches_sigma(r);
  // The covariance against the closed-form drift budget (docs/ekf.md).
  const DriftPoint& e = r.points.back();
  EXPECT_NEAR(e.pos_h_sigma / e.pos_h_closed_form, 1.0, 0.03);
  EXPECT_NEAR(e.pos_v_sigma / e.pos_v_closed_form, 1.0, 0.03);
  EXPECT_GT(e.pos_h_sigma, 5.0);  // ~12 m: IMU dead reckoning alone is useless after seconds
}

TEST(EkfPropagation, Figure8DriftMatchesCovariance) { expect_error_matches_sigma(study("figure8")); }

TEST(EkfPropagation, FullStateNeesConsistentWhileLinear) {
  for (const char* traj : {"hover", "figure8"}) {
    const DriftResult r = study(traj, 0.0005);
    EXPECT_GE(r.in_band_fraction, 0.85)
        << traj << ": ANEES band [" << r.anees_lo << ", " << r.anees_hi << "], ANEES at 10 s " << r.points.back().anees;
    expect_error_matches_sigma(r);
  }
}
