#include "qsim/renode_link.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

extern "C" {
#include "renode_api.h"
}

namespace qsim {

namespace {

int tcp_connect(int port, const char* what) {
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (fd < 0 || ::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof addr) != 0) {
    throw std::runtime_error(std::string(what) + " on port " + std::to_string(port) + ": " + std::strerror(errno));
  }
  const int one = 1;
  ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
  return fd;
}

std::string take_error(renode_error_t* e) {
  std::string msg = e && e->message ? e->message : "unknown error";
  renode_free_error(e);
  return msg;
}

}  // namespace

RenodeLink::RenodeLink(const Config& cfg) : cfg_(cfg) {
  bridge_decoder_init(&dec_);
  const std::string port = std::to_string(cfg_.control_port);
  if (renode_error_t* e = renode_connect(port.c_str(), &renode_)) {
    throw std::runtime_error("Renode external control on port " + port + ": " + take_error(e));
  }

  sock_ = tcp_connect(cfg_.uart_port, "bridge UART socket");
  if (cfg_.monitor_port > 0) {
    mon_ = tcp_connect(cfg_.monitor_port, "Renode monitor");
    // The greeting may hold several prompts while hil.resc is still running: send a
    // command that prints a marker and read until its answer, not just any prompt.
    std::string out = monitor_command("python \"print('qsim-ready ' + str(callable(feed)))\"");
    for (int i = 0; i < 100 && out.find("qsim-ready") == std::string::npos; ++i) out += monitor_command("");
    if (out.find("qsim-ready True") == std::string::npos) {
      throw std::runtime_error("Renode monitor: feed() is not defined (hil.resc includes hil_feed.py): " + out);
    }
  }

  run_for(cfg_.boot_s);
  std::optional<bridge_motor_t> none;
  receive(0, 0, none);  // discard anything from before the first step
}

RenodeLink::~RenodeLink() {
  if (sock_ >= 0) ::close(sock_);
  if (mon_ >= 0) ::close(mon_);
  if (renode_) {
    if (renode_error_t* e = renode_disconnect(&renode_)) renode_free_error(e);
  }
}

namespace {

// The monitor's prompt, "(machine) " at the start of the last line, once colour codes are
// removed.
bool ends_with_prompt(const std::string& raw) {
  std::string t;
  for (size_t i = 0; i < raw.size(); ++i) {
    if (raw[i] == '\x1b' && i + 1 < raw.size() && raw[i + 1] == '[') {
      i += 2;
      while (i < raw.size() && !std::isalpha(static_cast<unsigned char>(raw[i]))) ++i;
      continue;
    }
    t.push_back(raw[i]);
  }
  const size_t nl = t.find_last_of("\r\n");
  const std::string last = nl == std::string::npos ? t : t.substr(nl + 1);
  return last.size() >= 4 && last.front() == '(' && last.compare(last.size() - 2, 2, ") ") == 0;
}

}  // namespace

// Send one monitor line (if any) and return its output once the prompt is back.
std::string RenodeLink::monitor_command(const std::string& line) {
  if (!line.empty()) {
    const std::string l = line + "\n";
    for (size_t sent = 0; sent < l.size();) {
      const ssize_t w = ::send(mon_, l.data() + sent, l.size() - sent, MSG_NOSIGNAL);
      if (w <= 0) throw std::runtime_error("Renode monitor: send failed");
      sent += static_cast<size_t>(w);
    }
  }
  std::string out;
  pollfd p{mon_, POLLIN, 0};
  do {
    if (::poll(&p, 1, 10000) <= 0) throw std::runtime_error("Renode monitor: no prompt within 10 s");
    char buf[4096];
    const ssize_t n = ::recv(mon_, buf, sizeof buf, 0);
    if (n <= 0) throw std::runtime_error("Renode monitor closed");
    out.append(buf, static_cast<size_t>(n));
  } while (!ends_with_prompt(out));
  return out;
}

void RenodeLink::feed_sensors(const bridge_sensor_t& s, const std::vector<uint8_t>& uart_bytes) {
  constexpr double kR2D = 57.29577951308232, kG = 9.80665;
  char buf[256];
  std::snprintf(buf, sizeof buf, "feed(%.6f, %.6f, %.6f, %.6f, %.6f, %.6f, %.4f, %.3f)", s.gyro[0] * kR2D,
                s.gyro[1] * kR2D, s.gyro[2] * kR2D, s.accel[0] / kG, s.accel[1] / kG, s.accel[2] / kG,
                s.pressure_pa / 100.0, static_cast<double>(s.baro_temp_c));
  std::string cmd = std::string("python \"") + buf;
  if (!uart_bytes.empty()) {  // the step's frames, into the UART in the same command
    static const char* hex = "0123456789abcdef";
    cmd += "; rx('";
    for (uint8_t b : uart_bytes) {
      cmd += hex[b >> 4];
      cmd += hex[b & 15];
    }
    cmd += "')";
  }
  cmd += "\"";
  const auto t0 = std::chrono::steady_clock::now();
  const std::string out = monitor_command(cmd);
  stats_.feed_wall_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  if (out.find("rror") != std::string::npos || out.find("not defined") != std::string::npos) {
    throw std::runtime_error("Renode monitor: feed() failed: " + out);
  }
}

void RenodeLink::run_for(double seconds) {
  renode_time_t t;
  const auto us = static_cast<uint64_t>(std::llround(seconds * 1e6));
  if (renode_error_t* e = renode_create_time(us, TU_MICROSECONDS, &t)) {
    throw std::runtime_error("renode_create_time: " + take_error(e));
  }
  const auto t0 = std::chrono::steady_clock::now();
  if (renode_error_t* e = renode_run_for(renode_, t)) {
    throw std::runtime_error("renode_run_for: " + take_error(e));
  }
  stats_.run_wall_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

double RenodeLink::virtual_time_s() const {
  renode_time_t now = 0;
  if (renode_error_t* e = renode_get_current_time(renode_, &now)) {
    throw std::runtime_error("renode_get_current_time: " + take_error(e));
  }
  return renode_time_to_seconds(now);
}

void RenodeLink::receive(uint32_t want_seq, int wait_ms, std::optional<bridge_motor_t>& reply) {
  const auto t0 = std::chrono::steady_clock::now();
  struct Timer {
    std::chrono::steady_clock::time_point t0;
    double& acc;
    ~Timer() { acc += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); }
  } timer{t0, stats_.recv_wall_s};
  pollfd p{sock_, POLLIN, 0};
  int timeout = wait_ms;
  for (;;) {
    const int r = ::poll(&p, 1, timeout);
    if (r < 0 && errno == EINTR) continue;
    if (r <= 0) return;
    uint8_t buf[4096];
    const ssize_t n = ::recv(sock_, buf, sizeof buf, 0);
    if (n <= 0) throw std::runtime_error("bridge UART socket closed by Renode");
    for (ssize_t i = 0; i < n; ++i) {
      bridge_msg_t m;
      if (!bridge_decoder_push(&dec_, buf[i], &m)) continue;
      if (m.type == BRIDGE_MSG_TELEM) {  // for the ground station: kept, not counted as replies
        telem_.push_back(m.u.telem);
        continue;
      }
      if (m.type != BRIDGE_MSG_MOTOR) continue;
      ++stats_.frames_received;
      if (m.u.motor.sensor_seq == want_seq) {
        reply = m.u.motor;
      } else {
        ++stats_.stale;
      }
    }
    if (reply) timeout = 0;  // drain what's there, but no more waiting
  }
}

void RenodeLink::upload(const bridge_traj_t& t) {
  uint8_t f[BRIDGE_MAX_FRAME];
  const size_t n = bridge_encode_traj(&t, f, sizeof f);
  if (mon_ >= 0) {
    static const char* hex = "0123456789abcdef";
    std::string cmd = "python \"rx('";
    for (size_t i = 0; i < n; ++i) {
      cmd += hex[f[i] >> 4];
      cmd += hex[f[i] & 15];
    }
    cmd += "')\"";
    const std::string out = monitor_command(cmd);
    if (out.find("rror") != std::string::npos) throw std::runtime_error("Renode monitor: rx() failed: " + out);
  } else {
    for (size_t sent = 0; sent < n;) {
      const ssize_t w = ::send(sock_, f + sent, n - sent, MSG_NOSIGNAL);
      if (w <= 0) throw std::runtime_error("bridge UART socket: send failed");
      sent += static_cast<size_t>(w);
    }
  }
  run_for(cfg_.step_s);
}

std::optional<bridge_motor_t> RenodeLink::step(const bridge_sensor_t& in) {
  bridge_sensor_t sensor = in;
  if (mon_ >= 0) sensor.flags |= BRIDGE_SENSOR_PERIPH;
  uint8_t frame[BRIDGE_MAX_FRAME];
  const size_t n = bridge_encode_sensor(&sensor, frame, sizeof frame);
  std::vector<uint8_t> out(frame, frame + n);
  if (mon_ >= 0) {
    // Sensors and frame bytes in place before the step runs, in one monitor command.
    feed_sensors(sensor, out);
  } else {
    for (size_t sent = 0; sent < out.size();) {
      const ssize_t w = ::send(sock_, out.data() + sent, out.size() - sent, MSG_NOSIGNAL);
      if (w <= 0) throw std::runtime_error("bridge UART socket: send failed");
      sent += static_cast<size_t>(w);
    }
  }
  ++stats_.frames_sent;
  ++stats_.steps;

  std::optional<bridge_motor_t> reply;
  run_for(cfg_.step_s);
  receive(sensor.seq, cfg_.host_wait_ms, reply);
  int slices = 0;
  while (!reply && slices < cfg_.max_slices) {
    run_for(cfg_.slice_s);
    stats_.extra_virtual_s += cfg_.slice_s;
    ++slices;
    receive(sensor.seq, cfg_.host_wait_ms, reply);
  }
  if (reply) {
    ++stats_.replies;
    if (slices > 0) {
      ++stats_.late;
      if (stats_.late_steps.size() < 16) stats_.late_steps.push_back(sensor.seq);
    }
  } else {
    ++stats_.missing;
    if (stats_.missing_steps.size() < 16) stats_.missing_steps.push_back(sensor.seq);
  }
  stats_.crc_errors = dec_.crc_errors;
  stats_.bad_frames = dec_.bad_frames;
  stats_.overflows = dec_.overflows;
  return reply;
}

}  // namespace qsim
