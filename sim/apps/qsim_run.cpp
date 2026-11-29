// Open-loop scenario runner: writes a CSV log for scripts/plot_log.py.
//   qsim_run hover  out.csv [seconds]   rotors start at hover speed, commanded hover
//   qsim_run spinup out.csv [seconds]   rotors start at 0, commanded hover (shows motor lag)
//   qsim_run wind   out.csv [seconds]   hover in a 3 m/s +x wind (shows drag)
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <string>

#include "qsim/csv_logger.hpp"
#include "qsim/quadrotor.hpp"

using namespace qsim;

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s hover|spinup|wind out.csv [seconds]\n", argv[0]);
    return 2;
  }
  const std::string scenario = argv[1];
  const double t_end = argc > 3 ? std::atof(argv[3]) : 5.0;
  const double dt = 1e-3;

  const Quadrotor quad;
  const double w_hover = quad.hover_rotor_speed();
  QuadState s;
  s.body.p = Vec3(0, 0, 10.0);
  Environment env;
  if (scenario == "hover" || scenario == "wind") {
    s.rotor_speed.setConstant(w_hover);
  } else if (scenario != "spinup") {
    std::fprintf(stderr, "unknown scenario '%s'\n", scenario.c_str());
    return 2;
  }
  if (scenario == "wind") env.wind_world = Vec3(3.0, 0, 0);
  const Vec4 cmd = Vec4::Constant(w_hover);

  CsvLogger log(argv[2], {"t", "px", "py", "pz", "vx", "vy", "vz", "roll", "pitch", "yaw",
                          "wx", "wy", "wz", "rotor0", "rotor1", "rotor2", "rotor3"});
  const int n = static_cast<int>(t_end / dt);
  constexpr double deg = 180.0 / std::numbers::pi;
  for (int i = 0; i <= n; ++i) {
    if (i % 10 == 0) {  // log at 100 Hz
      const State& b = s.body;
      const Vec3 e = quat::to_euler_zyx(b.q) * deg;
      log.write({i * dt, b.p.x(), b.p.y(), b.p.z(), b.v.x(), b.v.y(), b.v.z(), e.x(), e.y(), e.z(),
                 b.w.x(), b.w.y(), b.w.z(), s.rotor_speed(0), s.rotor_speed(1), s.rotor_speed(2),
                 s.rotor_speed(3)});
    }
    s = quad.step(s, cmd, dt, env);
  }
  std::printf("%s: hover rotor speed %.2f rad/s, final z %.6f m, final v [%.4f %.4f %.4f] m/s\n",
              scenario.c_str(), w_hover, s.body.p.z(), s.body.v.x(), s.body.v.y(), s.body.v.z());
  return 0;
}
