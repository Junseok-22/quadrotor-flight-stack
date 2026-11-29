// Wind model: Dryden turbulence statistics and the 1 - cosine gust shape.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "qsim/wind.hpp"

using namespace qsim;

namespace {

constexpr double kFt = 0.3048;

// Turbulence components (u, v, w) in mean-wind axes for a vehicle hovering at 10 m.
std::vector<Vec3> sample(double w20, double mean, double t_end, double dt, std::uint64_t seed) {
  WindParams p;
  p.mean = Vec3(mean, 0, 0);
  p.w20 = w20;
  WindModel m(p, seed, dt);
  std::vector<Vec3> out;
  const int n = static_cast<int>(t_end / dt);
  out.reserve(n);
  for (int i = 0; i < n; ++i) {
    m.step(i * dt, Vec3(0, 0, 10), Vec3::Zero());
    out.push_back(m.turbulence());
  }
  return out;
}

double autocov(const std::vector<Vec3>& x, int axis, int lag) {
  double s = 0.0;
  const std::size_t n = x.size() - static_cast<std::size_t>(lag);
  for (std::size_t i = 0; i < n; ++i) s += x[i](axis) * x[i + lag](axis);
  return s / static_cast<double>(n);
}

}  // namespace

TEST(Dryden, LowAltitudeScalesMatchMilF8785C) {
  // h = 50 ft, W20 = 30 kt: sigma_w = 3 kt, sigma_u = sigma_w / (0.177 + 0.000823 h)^0.4.
  const double h = 50.0, w20 = 30.0 * 0.514444;
  const DrydenScales d = dryden_scales(h * kFt, w20);
  const double k = 0.177 + 0.000823 * h;
  EXPECT_NEAR(d.sigma_w, 0.1 * w20, 1e-12);
  EXPECT_NEAR(d.sigma_u, 0.1 * w20 / std::pow(k, 0.4), 1e-12);
  EXPECT_NEAR(d.L_w, h * kFt, 1e-12);
  EXPECT_NEAR(d.L_u, h / std::pow(k, 1.2) * kFt, 1e-9);
  // Below 10 ft the low-altitude model is held at 10 ft.
  EXPECT_DOUBLE_EQ(dryden_scales(0.5, w20).L_w, dryden_scales(10 * kFt, w20).L_w);
}

TEST(Dryden, ZeroIntensityIsSteadyWind) {
  WindParams p;
  p.mean = Vec3(3, -2, 0.5);
  WindModel m(p, 1, 1e-3);
  for (int i = 0; i < 100; ++i) EXPECT_EQ(m.step(i * 1e-3, Vec3(0, 0, 10), Vec3::Zero()), p.mean);
}

TEST(Dryden, VarianceAndCorrelationMatchTheSpectrum) {
  // Long run at 20 Hz (the model is exact for u and O(dt/T) for v, w; T >= 2 s here).
  // Expected autocovariance: u: s^2 exp(-tau/T), v/w: s^2 (1 - tau/(2T)) exp(-tau/T).
  const double dt = 0.05, V = 5.0, t_end = 4.0e4;
  const std::vector<Vec3> x = sample(kW20Moderate, V, t_end, dt, 7);
  const DrydenScales d = dryden_scales(10.0, kW20Moderate);
  const double sig[3] = {d.sigma_u, d.sigma_u, d.sigma_w};
  const double T[3] = {d.L_u / V, d.L_u / V, d.L_w / V};
  for (int a = 0; a < 3; ++a) {
    // Independent samples ~ t_end / (2 T): standard error of the variance ~ sqrt(4 T / t_end).
    const double tol = 5.0 * std::sqrt(4.0 * T[a] / t_end);
    EXPECT_NEAR(autocov(x, a, 0) / (sig[a] * sig[a]), 1.0, tol) << "axis " << a;
    const int lag = static_cast<int>(std::lround(T[a] / dt));
    const double expect = a == 0 ? std::exp(-1.0) : 0.5 * std::exp(-1.0);
    EXPECT_NEAR(autocov(x, a, lag) / (sig[a] * sig[a]), expect, tol) << "axis " << a;
  }
  // v/w: zero crossing of the autocovariance at tau = 2T (u stays positive).
  const int lag2 = static_cast<int>(std::lround(2.0 * T[2] / dt));
  EXPECT_NEAR(autocov(x, 2, lag2) / (sig[2] * sig[2]), 0.0, 0.05);
  EXPECT_GT(autocov(x, 0, static_cast<int>(std::lround(2.0 * T[0] / dt))), 0.0);
}

TEST(Dryden, StartsStationary) {
  // Ensemble over seeds at t = dt: variance already sigma^2 (no spin-up transient).
  const DrydenScales d = dryden_scales(10.0, kW20Light);
  double su = 0.0, sw = 0.0;
  const int n = 4000;
  for (int s = 1; s <= n; ++s) {
    const Vec3 x = sample(kW20Light, 5.0, 1e-3, 1e-3, static_cast<std::uint64_t>(s))[0];
    su += x.x() * x.x();
    sw += x.z() * x.z();
  }
  EXPECT_NEAR(su / n / (d.sigma_u * d.sigma_u), 1.0, 0.1);
  EXPECT_NEAR(sw / n / (d.sigma_w * d.sigma_w), 1.0, 0.1);
}

TEST(Dryden, SameSeedSameWind) {
  const std::vector<Vec3> a = sample(kW20Light, 4.0, 2.0, 1e-3, 3);
  const std::vector<Vec3> b = sample(kW20Light, 4.0, 2.0, 1e-3, 3);
  const std::vector<Vec3> c = sample(kW20Light, 4.0, 2.0, 1e-3, 4);
  EXPECT_EQ(a.back(), b.back());
  EXPECT_NE(a.back(), c.back());
}

TEST(Gust, OneMinusCosineShape) {
  Gust g;
  g.t_start = 1.0;
  g.rise = 0.5;
  g.hold = 2.0;
  g.amplitude = Vec3(0, 10, 0);
  EXPECT_EQ(g.at(0.99), Vec3::Zero());
  EXPECT_NEAR(g.at(1.25).y(), 5.0, 1e-12);   // half-way up the ramp
  EXPECT_NEAR(g.at(1.5).y(), 10.0, 1e-12);
  EXPECT_NEAR(g.at(3.4).y(), 10.0, 1e-12);
  EXPECT_NEAR(g.at(3.75).y(), 5.0, 1e-12);  // half-way down
  EXPECT_EQ(g.at(4.0), Vec3::Zero());
  // Smooth: no jump at the ramp ends.
  EXPECT_NEAR(g.at(1.5 - 1e-6).y(), 10.0, 1e-6);
  EXPECT_NEAR(g.at(1.0 + 1e-6).y(), 0.0, 1e-6);
}

TEST(Wind, GustAddsToMeanAndTurbulence) {
  WindParams p;
  p.mean = Vec3(2, 0, 0);
  Gust g;
  g.t_start = 0.0;
  g.rise = 0.1;
  g.hold = 1.0;
  g.amplitude = Vec3(0, 0, -3);
  p.gusts.push_back(g);
  WindModel m(p, 1, 1e-3);
  EXPECT_LT((m.step(0.5, Vec3(0, 0, 10), Vec3::Zero()) - Vec3(2, 0, -3)).norm(), 1e-12);
}
