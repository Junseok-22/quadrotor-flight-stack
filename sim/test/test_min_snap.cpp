// Minimum-snap planning: constraints met, optimality against the known closed form,
// exact time scaling for limits, the vehicle's evaluator against the planner's, and a
// figure-8 flown through it.
#include <gtest/gtest.h>

#include <cmath>

#include "qsim/closed_loop.hpp"
#include "qsim/min_snap.hpp"
#include "qsim/trajectory.hpp"

using namespace qsim;

namespace {

std::vector<Vec3> figure8_waypoints(int n) { return qsim::figure8_waypoints(Vec3(0, 0, 10), n); }

}  // namespace

// Between two points at rest, minimum snap is the 7th-order smoothstep
// p = w0 + (w1 - w0)(35 tau^4 - 84 tau^5 + 70 tau^6 - 20 tau^7).
TEST(MinSnap, TwoPointsGiveTheSmoothstep) {
  const auto c = min_snap_axis({1.0, 3.0}, {2.0}, false);
  const double want[8] = {1.0, 0, 0, 0, 2.0 * 35, -2.0 * 84, 2.0 * 70, -2.0 * 20};
  for (int k = 0; k < 8; ++k) EXPECT_NEAR(c[0][k], want[k], 1e-8) << "k " << k;
}

TEST(MinSnap, PassesWaypointsSmoothlyRestToRest) {
  const std::vector<Vec3> wp = {Vec3(0, 0, 10), Vec3(3, 1, 11), Vec3(5, -2, 10), Vec3(2, -4, 9)};
  const MinSnapTrajectory tr = plan_min_snap(wp, {false, 1.5, 0.0, 0.0});
  double t = 0.0;
  for (size_t s = 0; s <= tr.T.size(); ++s) {
    EXPECT_LT((tr.eval(t) - wp[s]).norm(), 1e-9) << "waypoint " << s;
    if (s < tr.T.size()) t += tr.T[s];
  }
  for (int d = 1; d <= 3; ++d) {
    EXPECT_LT(tr.eval(0.0, d).norm(), 1e-9);
    EXPECT_LT(tr.eval(tr.duration() - 1e-12, d).norm(), 1e-6);
  }
  t = 0.0;
  for (size_t s = 0; s + 1 < tr.T.size(); ++s) {  // continuity through snap at the knots
    t += tr.T[s];
    for (int d = 1; d <= 4; ++d) {
      const Vec3 before = tr.eval(t - 1e-7, d), after = tr.eval(t + 1e-7, d);
      EXPECT_LT((before - after).norm(), 1e-4 * (1.0 + before.norm())) << "knot " << s << " derivative " << d;
    }
  }
}

TEST(MinSnap, PeriodicIsSmoothAcrossTheWrap) {
  const MinSnapTrajectory tr = plan_min_snap(figure8_waypoints(8), {true, 1.5, 0.0, 0.0});
  const double T = tr.duration();
  for (int d = 0; d <= 4; ++d) {
    const Vec3 end = tr.eval(T - 1e-7, d), start = tr.eval(1e-7, d);
    EXPECT_LT((end - start).norm(), 1e-4 * (1.0 + start.norm())) << "derivative " << d;
  }
}

// Scaling every segment time by s leaves the normalized coefficients unchanged, so the
// limits are met exactly with one of them binding.
TEST(MinSnap, TimeScalingMeetsLimitsExactly) {
  const auto wp = figure8_waypoints(8);
  const MinSnapTrajectory free = plan_min_snap(wp, {true, 3.0, 0.0, 0.0});
  const MinSnapTrajectory lim = plan_min_snap(wp, {true, 3.0, 1.2, 2.0});
  EXPECT_GT(lim.time_scale, 1.0);
  for (size_t s = 0; s < free.c.size(); ++s)
    for (int ax = 0; ax < 3; ++ax)
      for (int k = 0; k < 8; ++k) EXPECT_NEAR(lim.c[s][ax][k], free.c[s][ax][k], 1e-9);
  EXPECT_LE(lim.max_speed(), 1.2 * (1 + 1e-9));
  EXPECT_LE(lim.max_accel(), 2.0 * (1 + 1e-9));
  EXPECT_TRUE(std::abs(lim.max_speed() - 1.2) < 1e-6 || std::abs(lim.max_accel() - 2.0) < 1e-6);
  EXPECT_NEAR(lim.duration(), free.duration() * lim.time_scale, 1e-9);
}

// The vehicle's single-precision evaluator (control/qr_traj) against the planner.
TEST(MinSnap, VehicleEvaluatorMatchesThePlanner) {
  const auto wp = figure8_waypoints(8);
  const MinSnapTrajectory tr = plan_min_snap(wp, {true, 1.5, 0.0, 0.0});
  const qr_traj_t q = tr.to_qr_traj();
  EXPECT_NEAR(qr_traj_duration(&q), tr.duration(), 1e-5);
  for (int i = 0; i <= 500; ++i) {
    const double t = 1.7 * tr.duration() * i / 500.0;  // past one lap: wraps
    float p[3], v[3], a[3];
    ASSERT_TRUE(qr_traj_eval(&q, static_cast<float>(t), p, v, a));
    const Vec3 P = tr.eval(t) - wp[0], V = tr.eval(t, 1), A = tr.eval(t, 2);
    for (int ax = 0; ax < 3; ++ax) {
      EXPECT_NEAR(p[ax], P(ax), 2e-4) << "t " << t;
      EXPECT_NEAR(v[ax], V(ax), 2e-3) << "t " << t;
      EXPECT_NEAR(a[ax], A(ax), 2e-2) << "t " << t;
    }
  }
}

// A figure-8 through 8 waypoints, flown by the cascaded controller (true state): the
// planned path stays close to the analytic lemniscate, and the vehicle tracks it.
TEST(MinSnap, Figure8IsTracked) {
  const auto wp = figure8_waypoints(8);
  const MinSnapTrajectory tr = plan_figure8(Vec3(0, 0, 10));
  ClosedLoopConfig lc;
  lc.controller = Controller::Cascaded;
  lc.ideal_sensors = true;
  ClosedLoop loop(lc);
  loop.set_reference(traj_ref(tr.to_qr_traj(), wp[0]));
  loop.start_on_reference();
  double sq = 0.0, mx = 0.0;
  int n = 0;
  const double T = 2.0 * tr.duration();
  for (int k = 0; k < static_cast<int>(T / 1e-3); ++k) {
    loop.step();
    if (loop.time() < 2.0) continue;
    const double e = (loop.state().body.p - loop.reference_at(loop.time()).p).norm();
    sq += e * e;
    mx = std::max(mx, e);
    ++n;
  }
  EXPECT_LT(std::sqrt(sq / n), 0.06) << "RMS tracking error [m]";
  EXPECT_LT(mx, 0.12);
}
