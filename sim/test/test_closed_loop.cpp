// Closed-loop tests: the C controller flying the nonlinear sim.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "qsim/closed_loop.hpp"

using namespace qsim;

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;

struct RefRow {
  double t, roll_deg, wx, torque_x;
};

std::vector<RefRow> load_matlab_reference() {
  std::ifstream in(std::string(QR_REPO_DIR) + "/docs/control/roll_step_ref.csv");
  std::vector<RefRow> rows;
  std::string line;
  std::getline(in, line);  // header
  while (std::getline(in, line)) {
    std::stringstream ss(line);
    RefRow r{};
    char c;
    ss >> r.t >> c >> r.roll_deg >> c >> r.wx >> c >> r.torque_x;
    rows.push_back(r);
  }
  return rows;
}

double roll_deg(const ClosedLoop& loop) { return quat::to_euler_zyx(loop.state().body.q).x() / kDeg; }

}  // namespace

TEST(ClosedLoop, RollStepMatchesMatlabDesign) {
  const std::vector<RefRow> ref = load_matlab_reference();
  ASSERT_GT(ref.size(), 900u) << "missing docs/control/roll_step_ref.csv";

  ClosedLoopConfig cfg;
  cfg.ideal_sensors = true;
  ClosedLoop loop(cfg);
  loop.set_attitude_setpoint(quat::exp(Vec3(10 * kDeg, 0, 0)));

  double sq = 0.0, max_err = 0.0, peak_torque = 0.0, peak_torque_ref = 0.0;
  for (const RefRow& r : ref) {
    ASSERT_NEAR(loop.time(), r.t, 1e-9);
    const double err = roll_deg(loop) - r.roll_deg;
    sq += err * err;
    max_err = std::max(max_err, std::abs(err));
    peak_torque = std::max(peak_torque, std::abs(loop.torque_command().x()));
    peak_torque_ref = std::max(peak_torque_ref, std::abs(r.torque_x));
    loop.step();
  }
  const double rms = std::sqrt(sq / static_cast<double>(ref.size()));
  RecordProperty("roll_rms_err_deg", std::to_string(rms));
  EXPECT_LT(rms, 0.1) << "max err " << max_err << " deg";
  EXPECT_LT(max_err, 0.3);
  EXPECT_NEAR(peak_torque, peak_torque_ref, 0.1 * peak_torque_ref);
}

TEST(ClosedLoop, HoverHoldsLevelWithNoisySensors) {
  ClosedLoop loop;  // full sensor noise, gyro bias
  double worst = 0.0;
  for (int i = 0; i < 5000; ++i) {
    loop.step();
    const Vec3 e = quat::to_euler_zyx(loop.state().body.q);
    worst = std::max({worst, std::abs(e.x()), std::abs(e.y())});
  }
  EXPECT_LT(worst / kDeg, 0.5);
}

TEST(ClosedLoop, BigRollStepSettlesDespiteSaturation) {
  ClosedLoopConfig cfg;
  cfg.ideal_sensors = true;
  ClosedLoop loop(cfg);
  loop.set_attitude_setpoint(quat::exp(Vec3(45 * kDeg, 0, 0)));
  double peak = 0.0;
  bool saturated = false;
  for (int i = 0; i < 2000; ++i) {
    loop.step();
    peak = std::max(peak, roll_deg(loop));
    saturated = saturated || std::abs(loop.rate_setpoint().x()) >= 3.8f - 1e-6f;
  }
  EXPECT_TRUE(saturated) << "scenario should hit the rate limit";
  EXPECT_LT(peak, 45.0 * 1.10);
  EXPECT_NEAR(roll_deg(loop), 45.0, 0.5);
}

TEST(ClosedLoop, YawStepSettles) {
  ClosedLoopConfig cfg;
  cfg.ideal_sensors = true;
  ClosedLoop loop(cfg);
  loop.set_attitude_setpoint(quat::exp(Vec3(0, 0, 10 * kDeg)));
  for (int i = 0; i < 3000; ++i) loop.step();
  const Vec3 e = quat::to_euler_zyx(loop.state().body.q) / kDeg;
  EXPECT_NEAR(e.z(), 10.0, 0.5);
  EXPECT_NEAR(e.x(), 0.0, 0.05);
  EXPECT_NEAR(e.y(), 0.0, 0.05);
}
