// Hardware-in-the-loop: the simulator's physics and sensor models fly the real flight
// firmware running on the emulated STM32F407 in Renode (start Renode with
// firmware/renode/hil.resc first; scripts/run_hil.sh does both).
//
//   qsim_hil [--steps N] [--control-port P] [--uart-port P] [--monitor-port P] [--frame-sensors]
//            [--noisy] [--start-x X] [--log out.csv] [--check]
// By default the IMU and barometer values are also fed into the emulated sensors each step
// (through Renode's monitor), so the firmware's own drivers read them; --frame-sensors
// leaves the sensors alone and the firmware takes them from the frames.
//
// Every step sends a SENSOR frame (IMU, barometer, true state), advances the emulation one
// step and applies the MOTOR frame that answered it on the next step, the same one-tick
// command delay as the in-process closed loop. --check exits non-zero unless every frame
// was answered, nothing failed its CRC and nothing arrived out of order.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>

#include "qsim/csv_logger.hpp"
#include "qsim/quadrotor.hpp"
#include "qsim/renode_link.hpp"
#include "qsim/sensors.hpp"

using namespace qsim;

int main(int argc, char** argv) {
  RenodeLink::Config link_cfg;
  long steps = 5000;
  bool noisy = false, check = false;
  double start_x = 0.0;  // start this far from the firmware's hold point (0, 0, 10) [m]
  std::string log_path;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> const char* {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "%s needs a value\n", a.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--steps") steps = std::atol(next());
    else if (a == "--control-port") link_cfg.control_port = std::atoi(next());
    else if (a == "--uart-port") link_cfg.uart_port = std::atoi(next());
    else if (a == "--monitor-port") link_cfg.monitor_port = std::atoi(next());
    else if (a == "--frame-sensors") link_cfg.monitor_port = 0;
    else if (a == "--noisy") noisy = true;
    else if (a == "--log") log_path = next();
    else if (a == "--check") check = true;
    else if (a == "--step-ms") link_cfg.step_s = std::atof(next()) * 1e-3;
    else if (a == "--host-wait-ms") link_cfg.host_wait_ms = std::atoi(next());
    else if (a == "--start-x") start_x = std::atof(next());
    else {
      std::fprintf(stderr,
                   "usage: %s [--steps N] [--control-port P] [--uart-port P] [--noisy] [--log out.csv] "
                   "[--check]\n",
                   argv[0]);
      return 2;
    }
  }

  const double dt = 1e-3;  // physics and sensor step (the link step defaults to the same)
  const QuadParams params;
  const Quadrotor quad(params);
  SensorSuite sensors(noisy ? SensorParams{} : SensorParams::ideal(), 1, dt);
  QuadState state;
  state.body.p = Vec3(start_x, 0, 10);
  state.rotor_speed.setConstant(quad.hover_rotor_speed());
  Vec4 rotor_active = state.rotor_speed, rotor_pending = state.rotor_speed;

  std::unique_ptr<CsvLogger> log;
  if (!log_path.empty()) {
    log = std::make_unique<CsvLogger>(
        log_path, std::vector<std::string>{"t", "x", "y", "z", "roll", "pitch", "yaw", "w0", "w1", "w2", "w3",
                                           "fresh", "virtual_t"});
  }

  RenodeLink link(link_cfg);
  const double t0_virtual = link.virtual_time_s();
  const auto wall0 = std::chrono::steady_clock::now();
  float pressure = 0.0f, baro_temp = 0.0f;
  bool have_baro = false;
  double err_max = 0.0, err_sq = 0.0;

  for (long k = 0; k < steps; ++k) {
    const double t = static_cast<double>(k) * dt;
    const Truth truth{t, state.body, quad.specific_force(state, Environment{})};
    const SensorOutput meas = sensors.update(static_cast<uint64_t>(k), truth);
    if (meas.baro) {
      pressure = static_cast<float>(meas.baro->pressure_pa);
      baro_temp = 25.0f;
      have_baro = true;
    }

    bridge_sensor_t s{};
    s.seq = static_cast<uint32_t>(k);
    s.time_us = static_cast<uint64_t>(std::llround(t * 1e6));
    for (int i = 0; i < 3; ++i) {
      s.gyro[i] = static_cast<float>(meas.imu->gyro(i));
      s.accel[i] = static_cast<float>(meas.imu->accel(i));
      s.pos[i] = static_cast<float>(state.body.p(i));
      s.vel[i] = static_cast<float>(state.body.v(i));
    }
    const Quat q = state.body.q.normalized();
    s.q[0] = static_cast<float>(q.w());
    s.q[1] = static_cast<float>(q.x());
    s.q[2] = static_cast<float>(q.y());
    s.q[3] = static_cast<float>(q.z());
    s.pressure_pa = pressure;
    s.baro_temp_c = baro_temp;
    s.flags = BRIDGE_SENSOR_IMU | BRIDGE_SENSOR_TRUTH | (have_baro ? BRIDGE_SENSOR_BARO : 0);

    const std::optional<bridge_motor_t> m = link.step(s);
    if (m) {
      for (int i = 0; i < 4; ++i) rotor_pending(i) = m->rotor_cmd[i];
    }

    state = quad.step(state, rotor_active, dt);
    rotor_active = rotor_pending;

    const double err = (state.body.p - Vec3(0, 0, 10)).norm();
    err_max = std::max(err_max, err);
    err_sq += err * err;
    if (log && k % 10 == 0) {
      const Vec3 e = quat::to_euler_zyx(state.body.q) * (180.0 / M_PI);
      log->write({t + dt, state.body.p.x(), state.body.p.y(), state.body.p.z(), e.x(), e.y(), e.z(),
                  rotor_active(0), rotor_active(1), rotor_active(2), rotor_active(3), m ? 1.0 : 0.0,
                  link.virtual_time_s() - t0_virtual});
    }
  }

  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
  const RenodeLink::Stats& st = link.stats();
  const double virt = link.virtual_time_s() - t0_virtual;
  std::printf("hil: %llu steps (%.3f s simulated, %.3f s virtual, %.1f s wall, %.2fx real time)\n",
              static_cast<unsigned long long>(st.steps), static_cast<double>(steps) * dt, virt, wall,
              static_cast<double>(steps) * dt / wall);
  std::printf("hil: frames sent %llu, received %llu, replies %llu, late %llu, missing %llu, stale %llu\n",
              static_cast<unsigned long long>(st.frames_sent),
              static_cast<unsigned long long>(st.frames_received),
              static_cast<unsigned long long>(st.replies), static_cast<unsigned long long>(st.late),
              static_cast<unsigned long long>(st.missing), static_cast<unsigned long long>(st.stale));
  std::printf("hil: decoder crc errors %u, bad frames %u, overflows %u; extra virtual time %.3f ms\n",
              st.crc_errors, st.bad_frames, st.overflows, st.extra_virtual_s * 1e3);
  const double per = st.steps ? 1e3 / static_cast<double>(st.steps) : 0.0;
  std::printf("hil: sensors %s; wall time per step: run %.2f ms, receive %.2f ms, feed %.2f ms\n",
              link_cfg.monitor_port > 0 ? "fed into the emulated IMU and barometer" : "from the frames only",
              st.run_wall_s * per, st.recv_wall_s * per, st.feed_wall_s * per);
  if (!st.late_steps.empty()) {
    std::printf("hil: late at steps");
    for (uint32_t k : st.late_steps) std::printf(" %u", k);
    std::printf("%s\n", st.late > st.late_steps.size() ? " ..." : "");
  }
  std::printf("hil: hover position error max %.4f m, rms %.4f m; final z %.3f m\n", err_max,
              std::sqrt(err_sq / static_cast<double>(steps)), state.body.p.z());

  if (check) {
    const bool lossless = st.missing == 0 && st.stale == 0 && st.crc_errors == 0 && st.bad_frames == 0 &&
                          st.overflows == 0 && st.replies == st.frames_sent;
    std::printf("hil: round trip %s\n", lossless ? "LOSSLESS" : "LOST OR DAMAGED FRAMES");
    return lossless ? 0 : 1;
  }
  return 0;
}
