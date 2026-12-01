#pragma once
// Telemetry to the ground station (ros2_ws/src/qr_ground): TELEM and TRUTH frames of
// firmware/lib/bridge/bridge_proto.h, one frame per UDP datagram.
#include <string>

#include "bridge_proto.h"

namespace qsim {

class TelemetryUdp {
 public:
  // "host:port"; throws on a bad address.
  explicit TelemetryUdp(const std::string& dest);
  ~TelemetryUdp();
  TelemetryUdp(const TelemetryUdp&) = delete;
  TelemetryUdp& operator=(const TelemetryUdp&) = delete;

  void send(const bridge_telem_t& t);
  void send(const bridge_truth_t& t);
  unsigned long sent() const { return sent_; }

 private:
  void send_frame(const uint8_t* f, size_t n);
  int sock_ = -1;
  unsigned char addr_[16] = {};  // sockaddr_in
  unsigned long sent_ = 0;
};

}  // namespace qsim
