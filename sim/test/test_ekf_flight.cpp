// Flight on the estimated state (the checkpoint): the cascaded C controller flies on the
// error-state EKF, which runs on the full sensor models. 8 seeds of 30 s per case;
// qsim_ekf_flight runs the larger study.
#include <gtest/gtest.h>

#include <cmath>

#include "qsim/ekf_flight.hpp"

using namespace qsim;

namespace {

EstFlightResult fly(const std::string& trajectory) {
  EstFlightConfig cfg;
  cfg.trajectory = trajectory;
  cfg.duration = 30.0;
  cfg.seeds = 8;
  return run_estimated_flight(cfg);
}

void expect_flies(const EstFlightResult& r) {
  EXPECT_LT(r.control_rms_h, 0.15) << "the controller follows its estimate";
  EXPECT_LT(r.control_rms_v, 0.05);
  EXPECT_LT(r.total_rms_h, 1.0) << "relative to the launch point: the GPS drift's change during the flight";
  EXPECT_LT(r.total_rms_v, 0.3) << "the barometer's drift";
  EXPECT_LT(r.nav_vel_rms, 0.05);
  EXPECT_LT(r.max_tilt_deg, 25.0);
  EXPECT_GT(r.mean_anees, r.anees_lo) << "closed-loop NEES";
  EXPECT_LT(r.mean_anees, r.anees_hi) << "closed-loop NEES";
}

}  // namespace

TEST(EkfFlight, Figure8OnEstimatedState) {
  const EstFlightResult r = fly("figure8");
  expect_flies(r);
  EXPECT_LT(r.control_rms_h, 2.0 * r.truth_fb_rms_h) << "close to the same flights on the true state";
}

TEST(EkfFlight, HoverOnEstimatedState) { expect_flies(fly("hover")); }
