#include "qsim/renode_link.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>

extern "C" {
#include "renode_api.h"
}

namespace qsim {

namespace {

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

  sock_ = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(cfg_.uart_port));
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (sock_ < 0 || ::connect(sock_, reinterpret_cast<sockaddr*>(&addr), sizeof addr) != 0) {
    throw std::runtime_error("bridge UART socket on port " + std::to_string(cfg_.uart_port) + ": " +
                             std::strerror(errno));
  }
  const int one = 1;
  ::setsockopt(sock_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);

  run_for(cfg_.boot_s);
  std::optional<bridge_motor_t> none;
  receive(0, 0, none);  // discard anything from before the first step
}

RenodeLink::~RenodeLink() {
  if (sock_ >= 0) ::close(sock_);
  if (renode_) {
    if (renode_error_t* e = renode_disconnect(&renode_)) renode_free_error(e);
  }
}

void RenodeLink::run_for(double seconds) {
  renode_time_t t;
  const auto us = static_cast<uint64_t>(std::llround(seconds * 1e6));
  if (renode_error_t* e = renode_create_time(us, TU_MICROSECONDS, &t)) {
    throw std::runtime_error("renode_create_time: " + take_error(e));
  }
  if (renode_error_t* e = renode_run_for(renode_, t)) {
    throw std::runtime_error("renode_run_for: " + take_error(e));
  }
}

double RenodeLink::virtual_time_s() const {
  renode_time_t now = 0;
  if (renode_error_t* e = renode_get_current_time(renode_, &now)) {
    throw std::runtime_error("renode_get_current_time: " + take_error(e));
  }
  return renode_time_to_seconds(now);
}

void RenodeLink::receive(uint32_t want_seq, int wait_ms, std::optional<bridge_motor_t>& reply) {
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
      if (!bridge_decoder_push(&dec_, buf[i], &m) || m.type != BRIDGE_MSG_MOTOR) continue;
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

std::optional<bridge_motor_t> RenodeLink::step(const bridge_sensor_t& sensor) {
  uint8_t frame[BRIDGE_MAX_FRAME];
  const size_t n = bridge_encode_sensor(&sensor, frame, sizeof frame);
  for (size_t sent = 0; sent < n;) {
    const ssize_t w = ::send(sock_, frame + sent, n - sent, MSG_NOSIGNAL);
    if (w <= 0) throw std::runtime_error("bridge UART socket: send failed");
    sent += static_cast<size_t>(w);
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
  }
  stats_.crc_errors = dec_.crc_errors;
  stats_.bad_frames = dec_.bad_frames;
  stats_.overflows = dec_.overflows;
  return reply;
}

}  // namespace qsim
