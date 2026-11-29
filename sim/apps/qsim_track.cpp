// Position tracking with the cascaded or geometric C controller.
//   qsim_track CONTROLLER TRAJECTORY out.csv [noisy]
//     CONTROLLER: cascaded | geometric | geometric_noff (no body-rate feed-forward)
//     TRAJECTORY: hover | step (2 m in x) | figure8 (8 s lap) | figure8_fast (4.5 s lap)
// Prints RMS / max 3D position error over the run.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <string>

#include "qsim/closed_loop.hpp"
#include "qsim/csv_logger.hpp"

using namespace qsim;

int main(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr,
                 "usage: %s cascaded|geometric|geometric_noff hover|step|figure8|figure8_fast out.csv [noisy]\n",
                 argv[0]);
    return 2;
  }
  const std::string ctrl = argv[1], traj = argv[2];
  ClosedLoopConfig cfg;
  cfg.ideal_sensors = !(argc > 4 && std::string(argv[4]) == "noisy");
  if (ctrl == "cascaded") {
    cfg.controller = Controller::Cascaded;
  } else if (ctrl == "geometric" || ctrl == "geometric_noff") {
    cfg.controller = Controller::Geometric;
    cfg.omega_feedforward = ctrl == "geometric";
  } else {
    std::fprintf(stderr, "unknown controller '%s'\n", ctrl.c_str());
    return 2;
  }

  const Vec3 c(0, 0, 10);
  double t_end = 10.0;
  ClosedLoop loop(cfg);
  if (traj == "hover") {
    loop.set_reference(hold(c));
  } else if (traj == "step") {
    loop.set_reference(hold(c + Vec3(2, 0, 0)));
    loop.state().body.p = c;
  } else if (traj == "figure8") {
    loop.set_reference(figure8(c, 2.0, 1.0, 8.0));
    t_end = 16.0;
  } else if (traj == "figure8_fast") {
    loop.set_reference(figure8(c, 2.0, 1.0, 4.5));
    t_end = 9.0;
  } else {
    std::fprintf(stderr, "unknown trajectory '%s'\n", traj.c_str());
    return 2;
  }
  if (traj != "step") loop.start_on_reference();

  constexpr double deg = 180.0 / std::numbers::pi;
  CsvLogger log(argv[3], {"t", "x", "y", "z", "xr", "yr", "zr", "vx", "vy", "vz", "roll", "pitch",
                          "yaw", "thrust", "tx", "ty", "tz", "err", "force_lim", "mix_sat", "tilt_err",
                          "fx", "fy", "fz"});
  double sq = 0.0, mx = 0.0;
  const int n = static_cast<int>(std::lround(t_end / cfg.dt));
  for (int i = 0; i < n; ++i) {
    loop.step();
    const State& b = loop.state().body;
    const RefSample r = loop.reference_at(loop.time());  // reference at the state's time
    const double err = (b.p - r.p).norm();
    sq += err * err;
    mx = std::max(mx, err);
    if (i % 10 == 0) {
      const Vec3 e = quat::to_euler_zyx(b.q) * deg;
      const Vec3 tq = loop.torque_command();
      const Vec3 f = loop.force_setpoint();
      const Vec3 b3 = b.q * Vec3::UnitZ();
      const double tilt_err = std::acos(std::clamp(b3.dot(f.normalized()), -1.0, 1.0)) * deg;
      log.write({loop.time(), b.p.x(), b.p.y(), b.p.z(), r.p.x(), r.p.y(), r.p.z(), b.v.x(), b.v.y(),
                 b.v.z(), e.x(), e.y(), e.z(), loop.thrust_command(), tq.x(), tq.y(), tq.z(), err,
                 loop.force_limited() ? 1.0 : 0.0, loop.mixer_saturated() ? 1.0 : 0.0, tilt_err,
                 f.x(), f.y(), f.z()});
    }
  }
  std::printf("%-15s %-13s RMS %.4f m  max %.4f m\n", ctrl.c_str(), traj.c_str(),
              std::sqrt(sq / n), mx);
  return 0;
}
