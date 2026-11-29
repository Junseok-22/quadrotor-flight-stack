// Position control in the loop: cascaded PID and geometric SE(3) C controllers.
// Thresholds sit ~20-30% above the measured values (docs/control_design.md) so a
// regression in either controller fails CI.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "qsim/closed_loop.hpp"

using namespace qsim;

namespace {

struct TrackStats {
  double rms = 0.0, max = 0.0;
};

ClosedLoop make(Controller c, bool ff = true, bool ideal = true) {
  ClosedLoopConfig cfg;
  cfg.controller = c;
  cfg.omega_feedforward = ff;
  cfg.ideal_sensors = ideal;
  return ClosedLoop(cfg);
}

TrackStats fly(ClosedLoop& loop, double t_end) {
  TrackStats r;
  const int n = static_cast<int>(std::lround(t_end / 1e-3));
  double sq = 0.0;
  for (int i = 0; i < n; ++i) {
    loop.step();
    const double e = (loop.state().body.p - loop.reference_at(loop.time()).p).norm();
    sq += e * e;
    r.max = std::max(r.max, e);
  }
  r.rms = std::sqrt(sq / n);
  return r;
}

TrackStats figure8_run(Controller c, double period, bool ff = true) {
  ClosedLoop loop = make(c, ff);
  loop.set_reference(figure8(Vec3(0, 0, 10), 2.0, 1.0, period));
  loop.start_on_reference();
  return fly(loop, 2 * period);
}

void step_metrics(Controller c, double& overshoot, double& settle) {
  ClosedLoop loop = make(c);
  loop.state().body.p = Vec3(0, 0, 10);
  loop.set_reference(hold(Vec3(2, 0, 10)));
  double x_max = 0.0;
  settle = 0.0;
  for (int i = 0; i < 8000; ++i) {
    loop.step();
    const double x = loop.state().body.p.x();
    x_max = std::max(x_max, x);
    if (std::abs(x - 2.0) > 0.05) settle = loop.time();
  }
  overshoot = (x_max - 2.0) / 2.0;
}

}  // namespace

TEST(Position, CascadedHoverHoldsWithNoisySensors) {
  ClosedLoop loop = make(Controller::Cascaded, true, /*ideal=*/false);
  loop.set_reference(hold(Vec3(0, 0, 10)));
  loop.start_on_reference();
  EXPECT_LT(fly(loop, 5.0).max, 0.02);
}

TEST(Position, GeometricHoverHoldsWithNoisySensors) {
  ClosedLoop loop = make(Controller::Geometric, true, /*ideal=*/false);
  loop.set_reference(hold(Vec3(0, 0, 10)));
  loop.start_on_reference();
  EXPECT_LT(fly(loop, 5.0).max, 0.02);
}

TEST(Position, StepResponses) {
  double os = 0, st = 0;
  step_metrics(Controller::Cascaded, os, st);
  EXPECT_LT(os, 0.02);
  EXPECT_LT(st, 2.8);
  step_metrics(Controller::Geometric, os, st);
  EXPECT_LT(os, 0.03);
  EXPECT_LT(st, 4.0);
}

TEST(Position, Figure8Tracking) {
  EXPECT_LT(figure8_run(Controller::Cascaded, 8.0).rms, 0.08);
  EXPECT_LT(figure8_run(Controller::Geometric, 8.0).rms, 0.14);
}

TEST(Position, FastFigure8Tracking) {
  const TrackStats casc = figure8_run(Controller::Cascaded, 4.5);
  const TrackStats geo = figure8_run(Controller::Geometric, 4.5);
  const TrackStats geo_noff = figure8_run(Controller::Geometric, 4.5, /*ff=*/false);
  EXPECT_LT(casc.rms, 0.20);
  EXPECT_LT(geo.rms, 0.21);
  // Without the flatness feed-forward the PD attitude law lags badly at ~40 deg tilt.
  EXPECT_LT(geo.rms, 0.3 * geo_noff.rms);
}

TEST(Trajectory, FlatBodyRatesIntegrateTheFlatAttitude) {
  // R(t + d) must equal R(t) Exp(omega d) to first order along the reference.
  const RefFn ref = figure8(Vec3::Zero(), 2.0, 1.0, 4.5);
  const double g = 9.80665, d = 1e-4;
  for (double t : {0.0, 0.7, 1.9, 3.3}) {
    Vec3 om, om_dot;
    flat_body_rates(ref, t, g, om, om_dot);
    const Mat3 R0 = flat_attitude(ref(t), g), R1 = flat_attitude(ref(t + d), g);
    const Mat3 pred = R0 * Eigen::AngleAxisd(om.norm() * d, om.normalized()).toRotationMatrix();
    EXPECT_LT((R1 - pred).norm(), 1e-6) << "t=" << t;
    Vec3 om2, unused;
    flat_body_rates(ref, t + d, g, om2, unused);
    EXPECT_LT(((om2 - om) / d - om_dot).norm(), 1e-3 * (1.0 + om_dot.norm())) << "t=" << t;
  }
}
