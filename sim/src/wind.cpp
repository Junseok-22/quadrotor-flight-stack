#include "qsim/wind.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace qsim {

namespace {

constexpr double kFt = 0.3048;
constexpr double kMinAirspeed = 1.0;  // frozen-turbulence floor for a hovering vehicle [m/s]
constexpr std::uint64_t kWindStream = 100;

// One step of a unit-variance Gauss-Markov process with time constant T.
double gauss_markov(double x, double T, double dt, double n) {
  const double a = std::exp(-dt / T);
  return a * x + std::sqrt(1.0 - a * a) * n;
}

// Second-order Dryden section (v or w), unit variance output.
double dryden2(double x[2], double T, double dt, double n) {
  x[0] = gauss_markov(x[0], T, dt, n);
  const double a = std::exp(-dt / T);
  x[1] = a * x[1] + (1.0 - a) * x[0];
  return (std::sqrt(3.0) * x[0] + (1.0 - std::sqrt(3.0)) * x[1]) / std::numbers::sqrt2;
}

}  // namespace

Vec3 Gust::at(double t) const {
  const double t1 = t_start + rise, t2 = t1 + hold, t3 = t2 + rise;
  double s = 0.0;
  if (t >= t_start && t < t1) {
    s = 0.5 * (1.0 - std::cos(std::numbers::pi * (t - t_start) / rise));
  } else if (t >= t1 && t < t2) {
    s = 1.0;
  } else if (t >= t2 && t < t3) {
    s = 0.5 * (1.0 + std::cos(std::numbers::pi * (t - t2) / rise));
  }
  return s * amplitude;
}

DrydenScales dryden_scales(double altitude_m, double w20) {
  const double h = std::clamp(altitude_m / kFt, 10.0, 1000.0);  // [ft]
  const double k = 0.177 + 0.000823 * h;
  DrydenScales d;
  d.sigma_w = 0.1 * w20;
  d.sigma_u = d.sigma_w / std::pow(k, 0.4);
  d.L_w = h * kFt;
  d.L_u = h / std::pow(k, 1.2) * kFt;
  return d;
}

WindModel::WindModel(const WindParams& p, std::uint64_t seed, double dt)
    : p_(p), rng_(seed, kWindStream), dt_(dt) {
  const Vec3 h(p.mean.x(), p.mean.y(), 0.0);
  const Vec3 u = h.norm() > 1e-6 ? Vec3(h.normalized()) : Vec3::UnitX();
  axes_.col(0) = u;
  axes_.col(1) = Vec3::UnitZ().cross(u);
  axes_.col(2) = Vec3::UnitZ();
  // Stationary start: x1 ~ N(0, 1), var(x2) = cov(x1, x2) = 1/2.
  xu_ = rng_.normal();
  for (double* x : {xv_, xw_}) {
    x[0] = rng_.normal();
    x[1] = 0.5 * (x[0] + rng_.normal());
  }
}

Vec3 WindModel::step(double t, const Vec3& position, const Vec3& velocity) {
  turb_.setZero();
  if (p_.w20 > 0.0) {
    const DrydenScales d = dryden_scales(position.z(), p_.w20);
    const double V = std::max((velocity - p_.mean).norm(), kMinAirspeed);
    const Vec3 n = rng_.normal3();
    const double u = d.sigma_u * (xu_ = gauss_markov(xu_, d.L_u / V, dt_, n.x()));
    const double v = d.sigma_u * dryden2(xv_, d.L_u / V, dt_, n.y());
    const double w = d.sigma_w * dryden2(xw_, d.L_w / V, dt_, n.z());
    turb_ = axes_ * Vec3(u, v, w);
  }
  Vec3 wind = p_.mean + turb_;
  for (const Gust& g : p_.gusts) wind += g.at(t);
  return wind;
}

}  // namespace qsim
