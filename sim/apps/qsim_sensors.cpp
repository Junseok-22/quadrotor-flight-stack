// Open-loop maneuver with the full sensor suite. Writes one CSV per sensor (each at
// its own rate) plus truth, for scripts/plot_sensors.py.
//   qsim_sensors OUT_DIR [seconds] [seed]
//
// Maneuver (thrust/torques through the mixer; roll/pitch stay level by symmetry):
//   0-1 s hover | 1-2 s climb (+15% thrust) | 2-3 s brake (-15%)
//   3-4 s yaw torque + | 4-5 s yaw torque - | then hover
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>

#include "qsim/csv_logger.hpp"
#include "qsim/quadrotor.hpp"
#include "qsim/sensors.hpp"

using namespace qsim;

namespace {

Vec4 maneuver(double t, double weight) {
  double thrust = weight, yaw = 0.0;
  if (t >= 1.0 && t < 2.0) thrust = 1.15 * weight;
  if (t >= 2.0 && t < 3.0) thrust = 0.85 * weight;
  if (t >= 3.0 && t < 4.0) yaw = 0.02;
  if (t >= 4.0 && t < 5.0) yaw = -0.02;
  return Vec4(thrust, 0.0, 0.0, yaw);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s OUT_DIR [seconds] [seed]\n", argv[0]);
    return 2;
  }
  const std::filesystem::path dir = argv[1];
  const double t_end = argc > 2 ? std::atof(argv[2]) : 8.0;
  const auto seed = static_cast<std::uint64_t>(argc > 3 ? std::atoll(argv[3]) : 1);
  std::filesystem::create_directories(dir);

  const double dt = 1e-3;
  const Quadrotor quad;
  const double weight = quad.params().body.mass * quad.params().body.gravity;
  SensorSuite sensors(SensorParams{}, seed, dt);
  const Environment env;

  QuadState s;
  s.body.p = Vec3(0, 0, 10.0);
  s.rotor_speed.setConstant(quad.hover_rotor_speed());

  CsvLogger truth_log((dir / "truth.csv").string(),
                      {"t", "px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy",
                       "wz", "fx", "fy", "fz"});
  CsvLogger imu_log((dir / "imu.csv").string(), {"t", "gx", "gy", "gz", "ax", "ay", "az"});
  CsvLogger baro_log((dir / "baro.csv").string(), {"t", "pressure_pa", "alt"});
  CsvLogger mag_log((dir / "mag.csv").string(), {"t", "mx", "my", "mz"});
  CsvLogger gps_log((dir / "gps.csv").string(),
                    {"t_valid", "t_arrival", "px", "py", "pz", "vx", "vy", "vz"});

  const auto n = static_cast<std::uint64_t>(t_end / dt);
  for (std::uint64_t k = 0; k <= n; ++k) {
    const double t = static_cast<double>(k) * dt;
    Truth tr{t, s.body, quad.specific_force(s, env)};
    const SensorOutput o = sensors.update(k, tr);

    if (k % 10 == 0) {
      const State& b = s.body;
      const Vec3& f = tr.specific_force_b;
      truth_log.write({t, b.p.x(), b.p.y(), b.p.z(), b.v.x(), b.v.y(), b.v.z(), b.q.w(), b.q.x(),
                       b.q.y(), b.q.z(), b.w.x(), b.w.y(), b.w.z(), f.x(), f.y(), f.z()});
    }
    if (o.imu) {
      const auto& m = *o.imu;
      imu_log.write({m.t, m.gyro.x(), m.gyro.y(), m.gyro.z(), m.accel.x(), m.accel.y(), m.accel.z()});
    }
    if (o.baro) baro_log.write({o.baro->t, o.baro->pressure_pa, o.baro->altitude_m});
    if (o.mag) mag_log.write({o.mag->t, o.mag->field_ut.x(), o.mag->field_ut.y(), o.mag->field_ut.z()});
    if (o.gps) {
      const auto& g = *o.gps;
      gps_log.write({g.t_valid, g.t_arrival, g.pos.x(), g.pos.y(), g.pos.z(), g.vel.x(), g.vel.y(),
                     g.vel.z()});
    }
    s = quad.step(s, quad.mix(maneuver(t, weight)), dt, env);
  }
  std::printf("wrote %s/{truth,imu,baro,mag,gps}.csv (%.1f s, seed %llu)\n", dir.c_str(), t_end,
              static_cast<unsigned long long>(seed));
  return 0;
}
