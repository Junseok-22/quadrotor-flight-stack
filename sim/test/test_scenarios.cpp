// CI gate: every scenario in standard_scenarios() for both controllers, seed 1.
// The release CI job also runs the 50-seed Monte Carlo (qsim_scenarios --seeds 50)
// against the same limits.
#include <gtest/gtest.h>

#include <cmath>
#include <set>
#include <string>

#include "qsim/scenario.hpp"

using namespace qsim;

namespace {

const std::vector<Scenario>& scenarios() {
  static const std::vector<Scenario> s = standard_scenarios();
  return s;
}

std::string id(const Scenario& s) { return s.name + "_" + controller_name(s.controller); }

class ScenarioTest : public testing::TestWithParam<std::size_t> {};

}  // namespace

TEST_P(ScenarioTest, MeetsLimits) {
  const Scenario& s = scenarios()[GetParam()];
  const ScenarioResult r = run_scenario(s);
  std::string why;
  for (const std::string& f : r.failures) why += "\n  " + f;
  EXPECT_TRUE(r.passed) << s.description << why;
}

INSTANTIATE_TEST_SUITE_P(Standard, ScenarioTest, testing::Range<std::size_t>(0, scenarios().size()),
                         [](const testing::TestParamInfo<std::size_t>& p) {
                           return id(scenarios()[p.param]);
                         });

TEST(ScenarioSet, BothControllersUniqueNamesAndRealLimits) {
  std::set<std::string> ids;
  int cascaded = 0, geometric = 0;
  for (const Scenario& s : scenarios()) {
    EXPECT_TRUE(ids.insert(id(s)).second) << "duplicate " << id(s);
    cascaded += s.controller == Controller::Cascaded;
    geometric += s.controller == Controller::Geometric;
    // Every scenario gates at least one performance metric beyond "did not crash".
    const Limits& l = s.limits;
    const bool gated = std::isfinite(l.rms_err) || std::isfinite(l.max_err) ||
                       std::isfinite(l.final_err) || std::isfinite(l.mission_time);
    EXPECT_TRUE(gated) << id(s);
  }
  EXPECT_EQ(cascaded, geometric);
  EXPECT_GE(cascaded, 8);
}

TEST(ScenarioRunner, FailsWhenALimitIsExceeded) {
  Scenario s = scenarios().front();
  s.duration = 6.0;
  s.limits.max_err = 1e-4;
  const ScenarioResult r = run_scenario(s);
  EXPECT_FALSE(r.passed);
  ASSERT_FALSE(r.failures.empty());
  EXPECT_NE(r.failures[0].find("max_err"), std::string::npos);
}

TEST(ScenarioRunner, IncompleteMissionFails) {
  Scenario s;
  s.duration = 2.0;  // far too short to reach a waypoint 50 m away
  s.waypoints = {{Vec3(50, 0, 10), 0.0}};
  const ScenarioResult r = run_scenario(s);
  EXPECT_FALSE(r.passed);
  EXPECT_EQ(r.waypoints_reached, 0);
  EXPECT_TRUE(std::isnan(r.mission_time));
}

TEST(ScenarioRunner, CrashIsCaughtByTheAltitudeFloor) {
  // Hover reference at 10 m, but the vehicle starts upside down at 2.5 m, dropping.
  Scenario s;
  s.duration = 3.0;
  s.trajectory = hold(Vec3(0, 0, 10));
  s.start_on_trajectory = false;
  s.start_position = Vec3(0, 0, 2.5);
  s.start_velocity = Vec3(0, 0, -4);
  s.start_attitude = Quat(Eigen::AngleAxisd(3.1, Vec3::UnitX()));
  s.limits.max_tilt_deg = 180.0;
  const ScenarioResult r = run_scenario(s);
  EXPECT_FALSE(r.passed);
  EXPECT_LT(r.min_altitude, s.limits.min_altitude);
}

TEST(ScenarioRunner, DeterministicForASeed) {
  Scenario s = scenarios().front();
  s.duration = 5.0;
  const ScenarioResult a = run_scenario(s), b = run_scenario(s);
  s.seed = 2;
  const ScenarioResult c = run_scenario(s);
  EXPECT_EQ(a.rms_err, b.rms_err);
  EXPECT_EQ(a.max_err, b.max_err);
  EXPECT_NE(a.rms_err, c.rms_err);
}
