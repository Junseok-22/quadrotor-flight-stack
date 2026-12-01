// A live telemetry source for the ground station without the emulator: the cascaded C
// controller flying on the error-state EKF in the simulator, paced to real time,
// sending TELEM (what the flight controller reports) and TRUTH (what only the simulation
// knows) over UDP at 50 Hz, in the same frames the firmware sends in the loop.
//   qsim_telemetry [--trajectory hover|figure8] [--duration S] [--speed X] [--seed N]
//                  [--udp host:port]   (default 127.0.0.1:14560)
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

#include "qsim/closed_loop.hpp"
#include "qsim/telemetry_udp.hpp"
#include "qsim/trajectory.hpp"

using namespace qsim;

int main(int argc, char** argv) {
  std::string traj = "figure8", dest = "127.0.0.1:14560";
  double duration = 120.0, speed = 1.0;
  std::uint64_t seed = 1;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) { std::fprintf(stderr, "%s needs a value\n", a.c_str()); std::exit(2); }
      return argv[++i];
    };
    if (a == "--trajectory") traj = next();
    else if (a == "--duration") duration = std::stod(next());
    else if (a == "--speed") speed = std::stod(next());
    else if (a == "--seed") seed = std::stoull(next());
    else if (a == "--udp") dest = next();
    else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
  }
  ClosedLoopConfig cfg;
  cfg.controller = Controller::Cascaded;
  cfg.estimate = true;
  cfg.seed = seed;
  ClosedLoop loop(cfg);
  const Vec3 c(0, 0, 10);
  loop.set_reference(traj == "hover" ? hold(c) : figure8(c, 2.0, 1.0, 8.0));
  loop.start_on_reference();
  TelemetryUdp udp(dest);
  std::printf("qsim_telemetry: %s on the EKF, %.0f s at %.1fx real time, TELEM + TRUTH at 50 Hz to %s\n",
              traj.c_str(), duration, speed, dest.c_str());

  const auto n = static_cast<long>(std::lround(duration / 1e-3));
  const auto wall0 = std::chrono::steady_clock::now();
  uint32_t seq = 0;
  for (long k = 0; k <= n; ++k) {
    loop.step();
    if (k % 20 != 0) continue;
    const double t = loop.time();
    std::this_thread::sleep_until(wall0 + std::chrono::duration<double>(t / speed));
    const auto t_us = static_cast<uint64_t>(std::llround(t * 1e6));

    const qr_ekf_t* f = loop.ekf();
    bridge_telem_t m{};
    m.seq = seq++;
    m.time_us = t_us;
    if (f) {
      for (int i = 0; i < 3; ++i) {
        m.pos[i] = f->x.p[i];
        m.vel[i] = f->x.v[i];
        m.pos_sigma[i] = std::sqrt(f->P[(QR_EKF_P + i) * (QR_EKF_N + 1)]);
        m.att_sigma[i] = std::sqrt(f->P[(QR_EKF_TH + i) * (QR_EKF_N + 1)]);
        m.gyro_bias[i] = f->x.bg[i];
        m.accel_bias[i] = f->x.ba[i];
      }
      for (int i = 0; i < 4; ++i) m.q[i] = f->x.q[i];
      m.est_status = BRIDGE_TELEM_RUNNING | BRIDGE_TELEM_ARMED;
    }
    const Vec3 sp = loop.reference_at(t).p + loop.home_offset();  // the setpoint as flown
    for (int i = 0; i < 3; ++i) m.pos_sp[i] = static_cast<float>(sp(i));
    for (int i = 0; i < 4; ++i) m.rotor_cmd[i] = static_cast<float>(loop.rotor_command()(i));
    udp.send(m);

    const State& x = loop.state().body;
    bridge_truth_t tr{};
    tr.time_us = t_us;
    const Vec3 ref = loop.reference_at(t).p;
    for (int i = 0; i < 3; ++i) {
      tr.pos[i] = static_cast<float>(x.p(i));
      tr.vel[i] = static_cast<float>(x.v(i));
      tr.ref[i] = static_cast<float>(ref(i));
    }
    tr.q[0] = static_cast<float>(x.q.w());
    tr.q[1] = static_cast<float>(x.q.x());
    tr.q[2] = static_cast<float>(x.q.y());
    tr.q[3] = static_cast<float>(x.q.z());
    udp.send(tr);
  }
  std::printf("qsim_telemetry: sent %lu frames\n", udp.sent());
  return 0;
}
