#pragma once
// Sensor models driven by a fixed simulation tick. Each sensor runs at an integer
// divisor of the sim rate and has its own RNG stream, so results are reproducible
// and changing one sensor does not perturb the others' noise.
//
// Noise conventions (continuous-time densities -> discrete std at sample period dt):
//   white noise:       sigma_d = density / sqrt(dt)
//   bias random walk:  b_{k+1} = b_k + rw * sqrt(dt) * N(0, 1)
//   Gauss-Markov:      e_{k+1} = a e_k + sigma * sqrt(1 - a^2) * N(0, 1),  a = exp(-dt / tau)
#include <cstdint>
#include <deque>
#include <optional>
#include <random>
#include <utility>
#include <vector>

#include "qsim/rigid_body.hpp"

namespace qsim {

// Ground truth handed to the sensors at one tick.
struct Truth {
  double t = 0.0;
  State x;
  Vec3 specific_force_b = Vec3::Zero();  // non-gravitational acceleration, body [m/s^2]
};

struct ImuParams {
  double rate_hz = 1000.0;
  double gyro_noise_density = 1.8665e-4;    // [rad/s/sqrt(Hz)]
  double gyro_bias_random_walk = 3.8785e-5; // [rad/s^2/sqrt(Hz)]
  double gyro_bias_initial = 0.005;         // turn-on bias, 1 sigma [rad/s]
  double gyro_range = 34.9;                 // +-2000 deg/s [rad/s]
  double accel_noise_density = 1.86e-3;     // [m/s^2/sqrt(Hz)]
  double accel_bias_random_walk = 6.0e-3;   // [m/s^3/sqrt(Hz)]
  double accel_bias_initial = 0.05;         // [m/s^2]
  double accel_range = 16.0 * 9.80665;      // +-16 g [m/s^2]
  // Failure: the accelerometer bias jumps by this much at this simulation time [s].
  double accel_bias_step_time = 1e30;
  Vec3 accel_bias_step = Vec3::Zero();      // [m/s^2]
};

struct BaroParams {
  double rate_hz = 50.0;
  double noise = 0.10;            // white altitude noise, 1 sigma [m]
  double drift_sigma = 0.30;      // Gauss-Markov altitude drift [m]
  double drift_tau = 100.0;       // [s]
  double home_altitude_msl = 0.0; // world z = 0 sits at this MSL altitude [m]
};

struct GpsParams {
  double rate_hz = 10.0;
  double latency = 0.1;                         // measurement age on arrival [s]
  Vec3 pos_noise = Vec3(0.2, 0.2, 0.4);         // white, 1 sigma ENU [m]
  Vec3 pos_drift_sigma = Vec3(0.8, 0.8, 1.5);   // Gauss-Markov [m]
  double pos_drift_tau = 60.0;                  // [s]
  Vec3 vel_noise = Vec3(0.05, 0.05, 0.10);      // [m/s]
  // Failures (by simulation time [s]): no fixes during an outage; during a glitch every
  // fix is offset (a receiver re-acquiring on a different solution).
  std::vector<std::pair<double, double>> outages;
  double glitch_start = 0.0, glitch_end = 0.0;
  Vec3 glitch_offset = Vec3::Zero();
};

struct MagParams {
  double rate_hz = 100.0;
  Vec3 field_world = Vec3(0.0, 22.0, -42.0);  // ENU [uT]: north + downward dip
  double noise = 0.4;                          // [uT]
  Vec3 hard_iron = Vec3::Zero();               // constant body-frame offset [uT]
};

struct SensorParams {
  ImuParams imu;
  BaroParams baro;
  GpsParams gps;
  MagParams mag;

  // All noise, biases and latency zeroed (rates kept) -- for testing.
  static SensorParams ideal();
};

struct ImuSample { double t; Vec3 gyro; Vec3 accel; };
struct BaroSample { double t; double pressure_pa; double altitude_m; };
struct MagSample { double t; Vec3 field_ut; };
struct GpsSample { double t_valid; double t_arrival; Vec3 pos; Vec3 vel; };

struct SensorOutput {
  std::optional<ImuSample> imu;
  std::optional<BaroSample> baro;
  std::optional<MagSample> mag;
  std::optional<GpsSample> gps;
};

// International Standard Atmosphere (troposphere).
double isa_pressure(double altitude_msl);
double isa_altitude(double pressure_pa);

class Rng {
 public:
  Rng(std::uint64_t seed, std::uint64_t stream);
  double normal() { return dist_(gen_); }
  Vec3 normal3() { return Vec3(normal(), normal(), normal()); }

 private:
  std::mt19937_64 gen_;
  std::normal_distribution<double> dist_{0.0, 1.0};
};

class Imu {
 public:
  Imu(const ImuParams& p, std::uint64_t seed);
  ImuSample sample(const Truth& truth);
  const Vec3& gyro_bias() const { return gyro_bias_; }
  const Vec3& accel_bias() const { return accel_bias_; }

 private:
  ImuParams p_;
  Rng rng_;
  double dt_;
  Vec3 gyro_bias_, accel_bias_;
  bool stepped_ = false;
};

class Baro {
 public:
  Baro(const BaroParams& p, std::uint64_t seed);
  BaroSample sample(const Truth& truth);
  double drift() const { return drift_; }  // altitude error of the latest sample, less white noise [m]

 private:
  BaroParams p_;
  Rng rng_;
  double drift_ = 0.0;
};

class Mag {
 public:
  Mag(const MagParams& p, std::uint64_t seed);
  MagSample sample(const Truth& truth);

 private:
  MagParams p_;
  Rng rng_;
};

class Gps {
 public:
  Gps(const GpsParams& p, std::uint64_t seed, double sim_dt);
  void record(const Truth& truth);    // call every sim tick (feeds the latency buffer)
  GpsSample sample(const Truth& now); // measurement of the state `latency` seconds ago
  const Vec3& drift() const { return drift_; }  // position error of the latest fix, less white noise [m]

 private:
  GpsParams p_;
  Rng rng_;
  std::size_t latency_ticks_;
  std::deque<Truth> history_;
  Vec3 drift_ = Vec3::Zero();
};

class SensorSuite {
 public:
  SensorSuite(const SensorParams& p, std::uint64_t seed, double sim_dt);
  SensorOutput update(std::uint64_t tick, const Truth& truth);
  const Imu& imu() const { return imu_; }
  const Baro& baro() const { return baro_; }
  const Gps& gps() const { return gps_; }

 private:
  static std::uint64_t period_ticks(double rate_hz, double sim_dt);
  SensorParams params_;
  Imu imu_;
  Baro baro_;
  Mag mag_;
  Gps gps_;
  std::uint64_t imu_period_, baro_period_, mag_period_, gps_period_;
};

}  // namespace qsim
