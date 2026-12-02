// Hardware-in-the-loop: the simulator's physics and sensor models fly the real flight
// firmware running on the emulated STM32F407 in Renode (start Renode with
// firmware/renode/hil.resc first; scripts/run_hil.sh does both).
//
//   qsim_hil [--scenario NAME] [--steps N] [--start-x X] [--noisy] [--gust V]
//            [--control-port P] [--uart-port P] [--monitor-port P] [--frame-sensors]
//            [--log out.csv] [--summary out.md] [--check] [--telemetry host:port]
//
// Every step sends a SENSOR frame (IMU, barometer, true state), sets the emulated IMU and
// barometer to the same values (so the firmware's drivers read them; --frame-sensors to
// skip), advances the emulation one step and applies the MOTOR frame that answered it on
// the next step: the same one-tick command delay as the in-process closed loop.
//
// Alongside, an in-process twin flies the same scenario: the same C controller inside the
// simulator (qsim::ClosedLoop), with the same physics, sensor noise seed and wind. The
// firmware on the emulated MCU has to fly like it.
//
// Scenarios (preset steps, start, sensors, wind and pass/fail limits):
//   hover_noisy  4 s hover at the hold point with the full sensor noise model
//   step_2m      a 2 m step in x (start 2 m short of the hold point), ideal sensors
//   gust         hover through a 6 m/s, 1-cosine side gust, ideal sensors
//   rotor_fail   the rear-right rotor dies in a noisy hover: the firmware's failure
//                detector must name it (MOTOR flags) within 50 ms, and nothing before
//   figure8_est  a minimum-snap figure-8 (planned here, uploaded to the firmware as TRAJ
//                frames during pre-flight) flown on the estimate, one lap
//   hover_est    flying on the estimate: the firmware's own EKF (and the twin's) on the
//                full sensor models, GPS and magnetometer in the frames, after a 2 s
//                pre-flight phase in which the filters converge with the vehicle held
// --check exits non-zero unless the link was lossless and the flight met its limits.
// --telemetry forwards the firmware's TELEM frames (50 Hz) to the ground station over
// UDP, with TRUTH frames from the simulation beside them.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <optional>
#include <string>

#include "qsim/closed_loop.hpp"
#include "qsim/min_snap.hpp"
#include "qsim/trajectory.hpp"
#include "qsim/csv_logger.hpp"
#include "qsim/quadrotor.hpp"
#include "qsim/renode_link.hpp"
#include "qsim/sensors.hpp"
#include "qsim/telemetry_udp.hpp"
#include "qsim/wind.hpp"

using namespace qsim;

namespace {

constexpr double kInf = 1e9;

struct Scenario {
  std::string name = "custom";
  long steps = 5000;
  double start_x = 0.0;
  bool noisy = false;
  double gust = 0.0;           // side gust amplitude [m/s], from t = 1 s, 0.5 s rise, 1.5 s hold
  bool estimate = false;       // fly on the EKF: GPS and magnetometer in the frames
  double preflight_s = 0.0;    // vehicle held, filters converging, before the flight
  bool figure8 = false;        // fly the uploaded minimum-snap figure-8 (else hold)
  int fail_rotor = -1;         // this rotor dies at fail_at [s] (-1: none)
  double fail_at = 0.0;
  double max_detect_latency = 0.05;  // [s]
  // Limits (kInf: not gated).
  double max_err = kInf;       // distance from the hold point, after settle_from [m]
  double settle_from = 0.0;    // [s]
  double final_err = kInf;     // at the end [m]
  double max_twin_diff = kInf; // HIL vs in-process twin, whole flight [m]
  double max_tilt_deg = 60.0;
};

Scenario preset(const std::string& name) {
  Scenario s;
  s.name = name;
  if (name == "hover_noisy") {
    s.steps = 4000;
    s.noisy = true;
    s.max_err = 0.05;  // sensor noise through quantised drivers; truth position
    s.final_err = 0.05;
    s.max_twin_diff = 0.05;
    s.max_tilt_deg = 5.0;
  } else if (name == "step_2m") {
    s.steps = 4000;
    s.start_x = -2.0;
    s.settle_from = 2.5;  // 5 cm settling is 2.25 s in-process
    s.max_err = 0.05;
    s.final_err = 0.02;
    s.max_twin_diff = 0.08;
    s.max_tilt_deg = 40.0;
  } else if (name == "gust") {
    s.steps = 5000;
    s.gust = 6.0;
    s.max_err = 0.60;  // in-process: 0.48 m peak for a 6 m/s gust
    s.final_err = 0.30; // in-process: 0.20 m, the velocity integrator's slow tail (docs/scenarios.md)
    s.max_twin_diff = 0.08;
    s.max_tilt_deg = 30.0;
  } else if (name == "hover_est") {
    s.steps = 4000;
    s.noisy = true;
    s.estimate = true;
    s.preflight_s = 2.0;
    s.max_err = 0.30;  // from the launch point: navigation error relative to home
    s.final_err = 0.30;
    s.max_twin_diff = 0.10;
    s.max_tilt_deg = 5.0;
  } else if (name == "rotor_fail") {
    s.steps = 2300;
    s.noisy = true;
    s.fail_rotor = 2;
    s.fail_at = 2.0;  // the vehicle tumbles after: only the detection is gated
  } else if (name == "figure8_est") {
    s.steps = 0;  // one lap, set once planned
    s.noisy = true;
    s.estimate = true;
    s.preflight_s = 2.0;
    s.figure8 = true;
    s.max_err = 0.50;  // from the launch-relative reference: navigation + tracking error
    s.final_err = 0.50;
    s.max_twin_diff = 0.10;
    s.max_tilt_deg = 25.0;
  } else if (name != "custom") {
    std::fprintf(stderr, "unknown scenario '%s' (hover_noisy, step_2m, gust, hover_est, figure8_est, rotor_fail)\n",
                 name.c_str());
    std::exit(2);
  }
  return s;
}

double tilt_deg(const Quat& q) {
  return std::acos(std::clamp((q * Vec3::UnitZ()).z(), -1.0, 1.0)) * 180.0 / M_PI;
}

}  // namespace

int main(int argc, char** argv) {
  RenodeLink::Config link_cfg;
  Scenario sc;
  bool check = false;
  std::string log_path, summary_path, telemetry_dest;
  // First pass: the scenario preset; later flags override it.
  for (int i = 1; i + 1 < argc; ++i) {
    if (std::string(argv[i]) == "--scenario") sc = preset(argv[i + 1]);
  }
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> const char* {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "%s needs a value\n", a.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--scenario") next();
    else if (a == "--steps") sc.steps = std::atol(next());
    else if (a == "--start-x") sc.start_x = std::atof(next());
    else if (a == "--noisy") sc.noisy = true;
    else if (a == "--gust") sc.gust = std::atof(next());
    else if (a == "--control-port") link_cfg.control_port = std::atoi(next());
    else if (a == "--uart-port") link_cfg.uart_port = std::atoi(next());
    else if (a == "--monitor-port") link_cfg.monitor_port = std::atoi(next());
    else if (a == "--frame-sensors") link_cfg.monitor_port = 0;
    else if (a == "--step-ms") link_cfg.step_s = std::atof(next()) * 1e-3;
    else if (a == "--host-wait-ms") link_cfg.host_wait_ms = std::atoi(next());
    else if (a == "--log") log_path = next();
    else if (a == "--summary") summary_path = next();
    else if (a == "--check") check = true;
    else if (a == "--telemetry") telemetry_dest = next();
    else {
      std::fprintf(stderr,
                   "usage: %s [--scenario hover_noisy|step_2m|gust|hover_est] [--steps N] [--start-x X] [--noisy] "
                   "[--gust V] [--control-port P] [--uart-port P] [--monitor-port P] [--frame-sensors] "
                   "[--log out.csv] [--summary out.md] [--check] [--telemetry host:port]\n",
                   argv[0]);
      return 2;
    }
  }

  const double dt = 1e-3;  // physics and sensor step (the link step defaults to the same)
  const Vec3 hold_point(0, 0, 10);
  const QuadParams params;
  const Quadrotor quad(params);
  SensorSuite sensors(sc.noisy ? SensorParams{} : SensorParams::ideal(), 1, dt);
  QuadState state;
  state.body.p = hold_point + Vec3(sc.start_x, 0, 0);
  // The reference, in the world: a hold, or the figure-8 from the launch point.
  qr_traj_t traj{};
  RefFn ref_at = hold(hold_point);
  if (sc.figure8) {
    const MinSnapTrajectory plan = plan_figure8(hold_point);
    traj = plan.to_qr_traj();
    ref_at = traj_ref(traj, hold_point);
    if (sc.steps <= 0) sc.steps = std::lround(plan.duration() / dt);
    state.body.v = ref_at(0.0).v;  // the lap starts moving
    std::printf("hil: minimum-snap figure-8: %d segments, %.2f s lap, max %.2f m/s, %.2f m/s^2\n", traj.n,
                plan.duration(), plan.max_speed(), plan.max_accel());
  }
  state.rotor_speed.setConstant(quad.hover_rotor_speed());
  Vec4 rotor_active = state.rotor_speed, rotor_pending = state.rotor_speed;

  // The in-process twin: the same C controller inside the simulator.
  ClosedLoopConfig twin_cfg;
  twin_cfg.controller = Controller::Cascaded;
  twin_cfg.ideal_sensors = !sc.noisy;
  twin_cfg.seed = 1;
  twin_cfg.estimate = sc.estimate;
  twin_cfg.estimator_warmup = sc.preflight_s;
  ClosedLoop twin(twin_cfg, params);
  twin.set_reference(ref_at);
  twin.state().body.p = state.body.p;
  twin.state().body.v = state.body.v;

  Gust gust;
  gust.t_start = 1.0;
  gust.rise = 0.5;
  gust.hold = 1.5;
  gust.amplitude = Vec3(0, sc.gust, 0);

  std::unique_ptr<CsvLogger> log;
  if (!log_path.empty()) {
    log = std::make_unique<CsvLogger>(
        log_path, std::vector<std::string>{"t", "x", "y", "z", "roll", "pitch", "yaw", "w0", "w1", "w2", "w3",
                                           "fresh", "twin_x", "twin_y", "twin_z", "twin_pitch", "wind_y"});
  }

  RenodeLink link(link_cfg);
  std::unique_ptr<TelemetryUdp> telemetry;
  if (!telemetry_dest.empty()) telemetry = std::make_unique<TelemetryUdp>(telemetry_dest);
  // The firmware's telemetry, as it arrives, and the simulation's truth at 50 Hz.
  const auto n_pre = static_cast<long>(std::lround(sc.preflight_s / dt / 100.0)) * 100;
  auto forward = [&](long frame_seq, const State& body) {
    if (!telemetry) return;
    for (const bridge_telem_t& t : link.take_telemetry()) telemetry->send(t);
    if (frame_seq % 20 != 0) return;
    bridge_truth_t tr{};
    tr.time_us = static_cast<uint64_t>(frame_seq) * 1000u;
    for (int i = 0; i < 3; ++i) {
      tr.pos[i] = static_cast<float>(body.p(i));
      tr.vel[i] = static_cast<float>(body.v(i));
      tr.ref[i] = static_cast<float>(ref_at(std::max(0.0, static_cast<double>(frame_seq - n_pre) * 1e-3)).p(i));
    }
    tr.q[0] = static_cast<float>(body.q.w());
    tr.q[1] = static_cast<float>(body.q.x());
    tr.q[2] = static_cast<float>(body.q.y());
    tr.q[3] = static_cast<float>(body.q.z());
    telemetry->send(tr);
  };

  const double t0_virtual = link.virtual_time_s();
  const auto wall0 = std::chrono::steady_clock::now();
  float pressure = 0.0f;
  bool have_baro = false;
  double err_max = 0.0, err_sq = 0.0, twin_diff_max = 0.0, tilt_max = 0.0, twin_err_max = 0.0;
  long n_scored = 0;
  long detect_step = -1;  // the first MOTOR frame flagging a rotor failure
  int detect_rotor = -1;
  double twin_detect_t = -1.0;

  // Fill a frame's sensor fields from one tick of the sensor models.
  auto fill = [&](bridge_sensor_t& s, const SensorOutput& meas, const State& body) {
    if (meas.baro) {
      pressure = static_cast<float>(meas.baro->pressure_pa);
      have_baro = true;
    }
    for (int i = 0; i < 3; ++i) {
      s.gyro[i] = static_cast<float>(meas.imu->gyro(i));
      s.accel[i] = static_cast<float>(meas.imu->accel(i));
      s.pos[i] = static_cast<float>(body.p(i));
      s.vel[i] = static_cast<float>(body.v(i));
    }
    const Quat q = body.q.normalized();
    s.q[0] = static_cast<float>(q.w());
    s.q[1] = static_cast<float>(q.x());
    s.q[2] = static_cast<float>(q.y());
    s.q[3] = static_cast<float>(q.z());
    s.pressure_pa = pressure;
    s.baro_temp_c = 25.0f;
    s.flags = BRIDGE_SENSOR_IMU | BRIDGE_SENSOR_TRUTH | (have_baro ? BRIDGE_SENSOR_BARO : 0);
    if (sc.estimate && meas.mag) {
      for (int i = 0; i < 3; ++i) s.mag[i] = static_cast<float>(meas.mag->field_ut(i));
      s.flags |= BRIDGE_SENSOR_MAG;
    }
    if (sc.estimate && meas.gps) {
      for (int i = 0; i < 3; ++i) {
        s.gps_pos[i] = static_cast<float>(meas.gps->pos(i));
        s.gps_vel[i] = static_cast<float>(meas.gps->vel(i));
      }
      s.gps_age = static_cast<float>(meas.gps->t_arrival - meas.gps->t_valid);
      s.flags |= BRIDGE_SENSOR_GPS;
    }
  };

  // Pre-flight: the vehicle held at its start, unaccelerated, the sensors and the
  // firmware's estimator running; the motor commands are ignored. Exactly the sensor
  // sequence the twin's warm-up draws (ClosedLoop::estimator_warmup), so both filters
  // see the same data.
  {
    State pre = state.body;
    pre.w.setZero();
    const Vec3 f = pre.q.conjugate() * Vec3(0, 0, params.body.gravity);
    const Vec3 p0 = pre.p;
    for (long k = 0; k < n_pre; ++k) {
      const double t = static_cast<double>(k - n_pre) * dt;
      pre.p = p0 + t * state.body.v;
      const SensorOutput meas = sensors.update(static_cast<uint64_t>(k), Truth{t, pre, f});
      bridge_sensor_t s{};
      s.seq = static_cast<uint32_t>(k);
      s.time_us = static_cast<uint64_t>(k) * 1000u;
      fill(s, meas, pre);
      s.flags |= BRIDGE_SENSOR_PREFLIGHT;
      // Upload the trajectory during pre-flight, a segment every 20 steps: each TRAJ frame
      // follows that step's SENSOR frame within the link's 200 bytes per millisecond.
      if (traj.n > 0 && k >= 20 && k % 20 == 0 && (k / 20 - 1) < traj.n) {
        const int i = static_cast<int>(k / 20 - 1);
        bridge_traj_t m{};
        m.index = static_cast<uint8_t>(i);
        m.count = traj.n;
        m.flags = traj.periodic ? BRIDGE_TRAJ_PERIODIC : 0;
        m.duration = traj.seg[i].duration;
        std::memcpy(m.c, traj.seg[i].c, sizeof m.c);
        link.send_with_next_step(m);
      }
      (void)link.step(s);
      forward(k, pre);
    }
  }

  for (long k = 0; k < sc.steps; ++k) {
    const double t = static_cast<double>(k) * dt;
    Environment env;
    env.wind_world = gust.at(t);
    if (sc.fail_rotor >= 0 && t >= sc.fail_at) env.rotor_effectiveness(sc.fail_rotor) = 0.0;
    const Truth truth{t, state.body, quad.specific_force(state, env)};
    const SensorOutput meas = sensors.update(static_cast<uint64_t>(k), truth);
    bridge_sensor_t s{};
    s.seq = static_cast<uint32_t>(n_pre + k);
    s.time_us = static_cast<uint64_t>(n_pre + k) * 1000u;
    fill(s, meas, state.body);

    const std::optional<bridge_motor_t> m = link.step(s);
    if (m && (m->flags & BRIDGE_MOTOR_ROTOR_FAILED) && detect_step < 0) {
      detect_step = k;
      detect_rotor = static_cast<int>(BRIDGE_MOTOR_FAILED_ROTOR(m->flags));
    }
    forward(n_pre + k, state.body);
    if (m) {
      for (int i = 0; i < 4; ++i) rotor_pending(i) = m->rotor_cmd[i];
    }
    state = quad.step(state, rotor_active, dt, env);
    rotor_active = rotor_pending;
    twin.step(env);
    if (twin.fdi().failed >= 0 && twin_detect_t < 0) twin_detect_t = twin.time();

    const double tt = t + dt;
    const Vec3 ref = ref_at(tt).p;
    const double err = (state.body.p - ref).norm();
    const double twin_err = (twin.state().body.p - ref).norm();
    const double diff = (state.body.p - twin.state().body.p).norm();
    twin_diff_max = std::max(twin_diff_max, diff);
    tilt_max = std::max(tilt_max, tilt_deg(state.body.q));
    if (tt >= sc.settle_from - 1e-9) {
      err_max = std::max(err_max, err);
      twin_err_max = std::max(twin_err_max, twin_err);
      err_sq += err * err;
      ++n_scored;
    }
    if (log && k % 10 == 0) {
      const Vec3 e = quat::to_euler_zyx(state.body.q) * (180.0 / M_PI);
      const Vec3 te = quat::to_euler_zyx(twin.state().body.q) * (180.0 / M_PI);
      const Vec3& tp = twin.state().body.p;
      log->write({tt, state.body.p.x(), state.body.p.y(), state.body.p.z(), e.x(), e.y(), e.z(),
                  rotor_active(0), rotor_active(1), rotor_active(2), rotor_active(3), m ? 1.0 : 0.0, tp.x(),
                  tp.y(), tp.z(), te.y(), env.wind_world.y()});
    }
  }

  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
  const RenodeLink::Stats& st = link.stats();
  const double virt = link.virtual_time_s() - t0_virtual;
  const double final_err = (state.body.p - ref_at(static_cast<double>(sc.steps) * dt).p).norm();
  const double sim_s = static_cast<double>(sc.steps) * dt;
  std::printf("hil: scenario %s: %llu steps (%.3f s simulated, %.3f s virtual, %.1f s wall, %.2fx real time)\n",
              sc.name.c_str(), static_cast<unsigned long long>(st.steps), sim_s, virt, wall, sim_s / wall);
  std::printf("hil: frames sent %llu, received %llu, replies %llu, late %llu, missing %llu, stale %llu\n",
              static_cast<unsigned long long>(st.frames_sent),
              static_cast<unsigned long long>(st.frames_received),
              static_cast<unsigned long long>(st.replies), static_cast<unsigned long long>(st.late),
              static_cast<unsigned long long>(st.missing), static_cast<unsigned long long>(st.stale));
  std::printf("hil: decoder crc errors %u, bad frames %u, overflows %u; extra virtual time %.3f ms\n",
              st.crc_errors, st.bad_frames, st.overflows, st.extra_virtual_s * 1e3);
  const double per = st.steps ? 1e3 / static_cast<double>(st.steps) : 0.0;
  std::printf("hil: sensors %s, sensor noise %s; wall time per step: run %.2f ms, receive %.2f ms, feed %.2f ms\n",
              link_cfg.monitor_port > 0 ? "fed into the emulated IMU and barometer" : "from the frames only",
              sc.noisy ? "on" : "off", st.run_wall_s * per, st.recv_wall_s * per, st.feed_wall_s * per);
  if (!st.missing_steps.empty()) {
    std::printf("hil: unanswered at steps");
    for (uint32_t k : st.missing_steps) std::printf(" %u", k);
    std::printf("%s\n", st.missing > st.missing_steps.size() ? " ..." : "");
  }
  if (!st.late_steps.empty()) {
    std::printf("hil: late at steps");
    for (uint32_t k : st.late_steps) std::printf(" %u", k);
    std::printf("%s\n", st.late > st.late_steps.size() ? " ..." : "");
  }
  std::printf("hil: flight: max error %.4f m (in-process twin %.4f m) after %.2f s, rms %.4f m, final %.4f m, "
              "max tilt %.1f deg; HIL vs twin max %.4f m\n",
              err_max, twin_err_max, sc.settle_from, n_scored ? std::sqrt(err_sq / static_cast<double>(n_scored)) : 0.0,
              final_err, tilt_max, twin_diff_max);

  const bool lossless = st.missing == 0 && st.stale == 0 && st.crc_errors == 0 && st.bad_frames == 0 &&
                        st.overflows == 0 && st.replies == st.frames_sent;
  std::string failures;
  auto gate = [&](const char* what, double v, double lim) {
    if (!(v <= lim)) {
      char b[96];
      std::snprintf(b, sizeof b, " %s %.4f > %.4f;", what, v, lim);
      failures += b;
    }
  };
  if (!lossless) failures += " link lost or damaged frames;";
  if (sc.fail_rotor >= 0) {
    // The vehicle tumbles after the failure: only the detection is gated.
    const double latency = detect_step < 0 ? 1e9 : static_cast<double>(detect_step) * dt + dt - sc.fail_at;
    std::printf("hil: rotor %d failed at %.3f s: firmware declared rotor %d after %.0f ms (in-process twin: %.0f ms)\n",
                sc.fail_rotor, sc.fail_at, detect_rotor, 1e3 * latency,
                twin_detect_t < 0 ? -1.0 : 1e3 * (twin_detect_t - sc.fail_at));
    if (detect_step >= 0 && static_cast<double>(detect_step) * dt < sc.fail_at) failures += " declared before the failure;";
    else if (detect_rotor != sc.fail_rotor) failures += " wrong or no rotor declared;";
    else gate("detect_latency", latency, sc.max_detect_latency);
  } else if (detect_step >= 0) {
    failures += " false rotor-failure alarm;";
  }
  if (sc.fail_rotor < 0) gate("max_err", err_max, sc.max_err);
  if (sc.fail_rotor < 0) {
    gate("final_err", final_err, sc.final_err);
    gate("twin_diff", twin_diff_max, sc.max_twin_diff);
    gate("tilt_deg", tilt_max, sc.max_tilt_deg);
  }
  const bool pass = failures.empty();
  std::printf("hil: %s%s\n", pass ? "PASS" : "FAIL:", failures.c_str());

  if (!summary_path.empty()) {
    if (FILE* f = std::fopen(summary_path.c_str(), "a")) {
      if (sc.fail_rotor >= 0) {  // a detection, not a flight: its latency in the error columns
        std::fprintf(f, "| %s | %s | %llu/%llu | %llu | rotor %d declared in %.0f ms | %.0f ms | – | – | – | %.2fx |\n",
                     sc.name.c_str(), pass ? "✅" : "❌", static_cast<unsigned long long>(st.replies),
                     static_cast<unsigned long long>(st.frames_sent), static_cast<unsigned long long>(st.late),
                     detect_rotor, detect_step < 0 ? -1.0 : 1e3 * (static_cast<double>(detect_step + 1) * dt - sc.fail_at),
                     twin_detect_t < 0 ? -1.0 : 1e3 * (twin_detect_t - sc.fail_at), sim_s / wall);
      } else {
        std::fprintf(f, "| %s | %s | %llu/%llu | %llu | %.1f | %.1f | %.1f | %.1f | %.1f | %.2fx |\n", sc.name.c_str(),
                     pass ? "✅" : "❌", static_cast<unsigned long long>(st.replies),
                     static_cast<unsigned long long>(st.frames_sent), static_cast<unsigned long long>(st.late),
                     100 * err_max, 100 * twin_err_max, 100 * final_err, 100 * twin_diff_max, tilt_max, sim_s / wall);
      }
      std::fclose(f);
    }
  }
  return check && !pass ? 1 : 0;
}
