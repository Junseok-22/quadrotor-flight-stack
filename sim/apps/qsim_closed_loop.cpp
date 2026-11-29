// Closed-loop attitude scenarios with the C controller in the loop.
//   qsim_closed_loop SCENARIO out.csv [seed]
//     roll_step        10 deg roll step, ideal sensors (compare with MATLAB)
//     roll_step_noisy  10 deg roll step, full sensor noise model
//     big_roll_step    45 deg roll step (rate limit, torque saturation, anti-windup)
//     yaw_step         10 deg yaw step
//     hover_noisy      hold level for 5 s with noisy sensors
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <string>

#include "qsim/closed_loop.hpp"
#include "qsim/csv_logger.hpp"

using namespace qsim;

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s roll_step|roll_step_noisy|big_roll_step|yaw_step|hover_noisy out.csv [seed]\n",
                 argv[0]);
    return 2;
  }
  const std::string sc = argv[1];
  constexpr double deg = std::numbers::pi / 180.0;

  ClosedLoopConfig cfg;
  cfg.ideal_sensors = sc == "roll_step" || sc == "big_roll_step" || sc == "yaw_step";
  cfg.seed = argc > 3 ? std::strtoull(argv[3], nullptr, 10) : 1;
  ClosedLoop loop(cfg);
  loop.state().body.p = Vec3(0, 0, 10.0);

  Vec3 sp_rotvec = Vec3::Zero();
  double t_end = 1.0;
  if (sc == "roll_step" || sc == "roll_step_noisy") {
    sp_rotvec = Vec3(10 * deg, 0, 0);
  } else if (sc == "big_roll_step") {
    sp_rotvec = Vec3(45 * deg, 0, 0);
    t_end = 2.0;
  } else if (sc == "yaw_step") {
    sp_rotvec = Vec3(0, 0, 10 * deg);
    t_end = 3.0;
  } else if (sc == "hover_noisy") {
    t_end = 5.0;
  } else {
    std::fprintf(stderr, "unknown scenario '%s'\n", sc.c_str());
    return 2;
  }
  loop.set_attitude_setpoint(quat::exp(sp_rotvec));

  CsvLogger log(argv[2], {"t", "roll", "pitch", "yaw", "wx", "wy", "wz", "sp_wx", "sp_wy", "sp_wz",
                          "tx", "ty", "tz", "rotor0", "rotor1", "rotor2", "rotor3", "pz", "sat"});
  const int n = static_cast<int>(std::lround(t_end / cfg.dt));
  for (int i = 0; i <= n; ++i) {
    const State& b = loop.state().body;
    const Vec3 e = quat::to_euler_zyx(b.q) / deg;
    const Vec3 sp = loop.rate_setpoint(), tq = loop.torque_command();
    const Vec4& r = loop.rotor_command();
    log.write({loop.time(), e.x(), e.y(), e.z(), b.w.x(), b.w.y(), b.w.z(), sp.x(), sp.y(), sp.z(),
               tq.x(), tq.y(), tq.z(), r(0), r(1), r(2), r(3), b.p.z(),
               loop.mixer_saturated() ? 1.0 : 0.0});
    loop.step();
  }
  const Vec3 e = quat::to_euler_zyx(loop.state().body.q) / deg;
  std::printf("%s: final roll %.3f pitch %.3f yaw %.3f deg\n", sc.c_str(), e.x(), e.y(), e.z());
  return 0;
}
