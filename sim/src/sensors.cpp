#include "qsim/sensors.hpp"

#include <cmath>
#include <stdexcept>

namespace qsim {

namespace {

constexpr double kP0 = 101325.0;   // sea-level pressure [Pa]
constexpr double kT0 = 288.15;     // sea-level temperature [K]
constexpr double kLapse = 0.0065;  // [K/m]
constexpr double kExp = 5.255877;  // g M / (R L)

// One step of a first-order Gauss-Markov process with stationary std `sigma`.
double gauss_markov(double e, double dt, double sigma, double tau, double n) {
  if (sigma <= 0.0) return 0.0;
  const double a = std::exp(-dt / tau);
  return a * e + sigma * std::sqrt(1.0 - a * a) * n;
}

}  // namespace

SensorParams SensorParams::ideal() {
  SensorParams p;
  p.imu.gyro_noise_density = p.imu.gyro_bias_random_walk = p.imu.gyro_bias_initial = 0.0;
  p.imu.accel_noise_density = p.imu.accel_bias_random_walk = p.imu.accel_bias_initial = 0.0;
  p.baro.noise = p.baro.drift_sigma = 0.0;
  p.gps.latency = 0.0;
  p.gps.pos_noise = p.gps.pos_drift_sigma = p.gps.vel_noise = Vec3::Zero();
  p.mag.noise = 0.0;
  return p;
}

double isa_pressure(double altitude_msl) {
  return kP0 * std::pow(1.0 - kLapse * altitude_msl / kT0, kExp);
}

double isa_altitude(double pressure_pa) {
  return kT0 / kLapse * (1.0 - std::pow(pressure_pa / kP0, 1.0 / kExp));
}

Rng::Rng(std::uint64_t seed, std::uint64_t stream) {
  std::seed_seq seq{static_cast<std::uint32_t>(seed), static_cast<std::uint32_t>(seed >> 32),
                    static_cast<std::uint32_t>(stream)};
  gen_.seed(seq);
}

// ---------------- IMU ----------------
Imu::Imu(const ImuParams& p, std::uint64_t seed) : p_(p), rng_(seed, 1), dt_(1.0 / p.rate_hz) {
  gyro_bias_ = p_.gyro_bias_initial * rng_.normal3();
  accel_bias_ = p_.accel_bias_initial * rng_.normal3();
}

ImuSample Imu::sample(const Truth& truth) {
  const double sq = std::sqrt(dt_);
  gyro_bias_ += p_.gyro_bias_random_walk * sq * rng_.normal3();
  accel_bias_ += p_.accel_bias_random_walk * sq * rng_.normal3();
  if (!stepped_ && truth.t >= p_.accel_bias_step_time) {
    accel_bias_ += p_.accel_bias_step;
    stepped_ = true;
  }

  Vec3 gyro = truth.x.w + gyro_bias_ + (p_.gyro_noise_density / sq) * rng_.normal3();
  Vec3 accel = truth.specific_force_b + accel_bias_ + (p_.accel_noise_density / sq) * rng_.normal3();
  gyro = gyro.cwiseMax(-p_.gyro_range).cwiseMin(p_.gyro_range);
  accel = accel.cwiseMax(-p_.accel_range).cwiseMin(p_.accel_range);
  return {truth.t, gyro, accel};
}

// ---------------- Barometer ----------------
Baro::Baro(const BaroParams& p, std::uint64_t seed) : p_(p), rng_(seed, 2) {
  drift_ = p_.drift_sigma * rng_.normal();
}

BaroSample Baro::sample(const Truth& truth) {
  drift_ = gauss_markov(drift_, 1.0 / p_.rate_hz, p_.drift_sigma, p_.drift_tau, rng_.normal());
  const double alt = truth.x.p.z() + drift_ + p_.noise * rng_.normal();
  const double pressure = isa_pressure(p_.home_altitude_msl + alt);
  return {truth.t, pressure, isa_altitude(pressure) - p_.home_altitude_msl};
}

// ---------------- Magnetometer ----------------
Mag::Mag(const MagParams& p, std::uint64_t seed) : p_(p), rng_(seed, 3) {}

MagSample Mag::sample(const Truth& truth) {
  const Vec3 b = truth.x.q.conjugate() * p_.field_world + p_.hard_iron + p_.noise * rng_.normal3();
  return {truth.t, b};
}

// ---------------- GPS ----------------
Gps::Gps(const GpsParams& p, std::uint64_t seed, double sim_dt)
    : p_(p), rng_(seed, 4),
      latency_ticks_(static_cast<std::size_t>(std::lround(p.latency / sim_dt))) {
  drift_ = p_.pos_drift_sigma.cwiseProduct(rng_.normal3());
}

void Gps::record(const Truth& truth) {
  history_.push_back(truth);
  while (history_.size() > latency_ticks_ + 1) history_.pop_front();
}

GpsSample Gps::sample(const Truth& now) {
  // Before the buffer fills (first `latency` seconds) the oldest entry is used.
  const Truth& old = history_.empty() ? now : history_.front();
  const double dt = 1.0 / p_.rate_hz;
  for (int i = 0; i < 3; ++i) {
    drift_(i) = gauss_markov(drift_(i), dt, p_.pos_drift_sigma(i), p_.pos_drift_tau, rng_.normal());
  }
  Vec3 pos = old.x.p + drift_ + p_.pos_noise.cwiseProduct(rng_.normal3());
  if (now.t >= p_.glitch_start && now.t < p_.glitch_end) pos += p_.glitch_offset;
  const Vec3 vel = old.x.v + p_.vel_noise.cwiseProduct(rng_.normal3());
  return {old.t, now.t, pos, vel};
}

// ---------------- Suite ----------------
std::uint64_t SensorSuite::period_ticks(double rate_hz, double sim_dt) {
  const double ratio = 1.0 / (rate_hz * sim_dt);
  const auto n = static_cast<std::uint64_t>(std::lround(ratio));
  if (n == 0 || std::abs(ratio - static_cast<double>(n)) > 1e-9) {
    throw std::invalid_argument("sensor rate must divide the simulation rate");
  }
  return n;
}

SensorSuite::SensorSuite(const SensorParams& p, std::uint64_t seed, double sim_dt)
    : params_(p), imu_(p.imu, seed), baro_(p.baro, seed), mag_(p.mag, seed), gps_(p.gps, seed, sim_dt),
      imu_period_(period_ticks(p.imu.rate_hz, sim_dt)),
      baro_period_(period_ticks(p.baro.rate_hz, sim_dt)),
      mag_period_(period_ticks(p.mag.rate_hz, sim_dt)),
      gps_period_(period_ticks(p.gps.rate_hz, sim_dt)) {}

SensorOutput SensorSuite::update(std::uint64_t tick, const Truth& truth) {
  SensorOutput out;
  gps_.record(truth);
  if (tick % imu_period_ == 0) out.imu = imu_.sample(truth);
  if (tick % baro_period_ == 0) out.baro = baro_.sample(truth);
  if (tick % mag_period_ == 0) out.mag = mag_.sample(truth);
  if (tick % gps_period_ == 0) {
    bool outage = false;
    for (const auto& [t0, t1] : params_.gps.outages) outage |= truth.t >= t0 && truth.t < t1;
    if (!outage) out.gps = gps_.sample(truth);
  }
  return out;
}

}  // namespace qsim
