#include "qsim/telemetry_udp.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <stdexcept>

namespace qsim {

TelemetryUdp::TelemetryUdp(const std::string& dest) {
  const auto colon = dest.rfind(':');
  if (colon == std::string::npos) throw std::invalid_argument("telemetry destination must be host:port");
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(static_cast<uint16_t>(std::stoi(dest.substr(colon + 1))));
  std::string host = dest.substr(0, colon);
  if (host == "localhost") host = "127.0.0.1";
  if (inet_pton(AF_INET, host.c_str(), &a.sin_addr) != 1) throw std::invalid_argument("bad telemetry host: " + host);
  static_assert(sizeof addr_ >= sizeof(sockaddr_in));
  std::memcpy(addr_, &a, sizeof a);
  sock_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (sock_ < 0) throw std::runtime_error("telemetry: socket failed");
}

TelemetryUdp::~TelemetryUdp() {
  if (sock_ >= 0) ::close(sock_);
}

void TelemetryUdp::send_frame(const uint8_t* f, size_t n) {
  // Best effort, like a radio link: a full socket buffer drops the frame.
  if (::sendto(sock_, f, n, MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(addr_), sizeof(sockaddr_in)) ==
      static_cast<ssize_t>(n)) {
    ++sent_;
  }
}

void TelemetryUdp::send(const bridge_telem_t& t) {
  uint8_t f[BRIDGE_MAX_FRAME];
  send_frame(f, bridge_encode_telem(&t, f, sizeof f));
}

void TelemetryUdp::send(const bridge_truth_t& t) {
  uint8_t f[BRIDGE_MAX_FRAME];
  send_frame(f, bridge_encode_truth(&t, f, sizeof f));
}

}  // namespace qsim
