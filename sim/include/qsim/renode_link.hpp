#pragma once
// Hardware-in-the-loop link to the flight firmware running in Renode
// (firmware/renode/hil.resc). Three connections:
//   control  Renode's external-control API: advances the emulation's virtual time, so
//            the simulator and the emulated MCU move in lockstep, one step per call;
//   bridge   the TCP socket Renode attaches to the MCU's USART3, carrying the
//            COBS/CRC-16 frames of firmware/lib/bridge/bridge_proto.h;
//   monitor  Renode's monitor: each step, feed() (hil_feed.py) sets the emulated IMU and
//            barometer to the step's values, so the firmware's own SPI and I2C drivers
//            read them. The command returns before the step runs, so the values are in
//            place when the firmware reads them. Off with monitor_port = 0 (the frame's
//            copies are then used directly).
//
// step() sends the SENSOR frame for this step, runs the MCU for one step of virtual
// time and returns the MOTOR frame that answers it. Bytes still crossing the host's TCP
// stack when the step ends are waited for in real time; a reply the firmware has
// genuinely not produced yet costs extra virtual time in short slices, and is counted
// as late.
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "bridge_proto.h"

struct renode;  // renode_api.h

namespace qsim {

class RenodeLink {
 public:
  struct Config {
    int control_port = 3456;
    int uart_port = 3457;
    int monitor_port = 3458;  // 0: don't feed the emulated sensors
    double step_s = 1e-3;     // virtual time per step
    double boot_s = 0.05;     // run before the first step: firmware boot
    double slice_s = 50e-6;   // extra virtual time while a reply is late
    int max_slices = 40;      // then give up on that reply (2 ms)
    int host_wait_ms = 5;     // real time to wait for bytes already on their way
  };
  struct Stats {
    uint64_t steps = 0, frames_sent = 0, frames_received = 0, replies = 0;
    uint64_t late = 0;        // the reply needed extra virtual time
    std::vector<uint32_t> late_steps;     // the first few, for diagnosis
    std::vector<uint32_t> missing_steps;  // likewise
    uint64_t missing = 0;     // no reply at all
    uint64_t stale = 0;       // MOTOR frames answering an earlier SENSOR frame
    uint32_t crc_errors = 0, bad_frames = 0, overflows = 0;
    double extra_virtual_s = 0.0;
    double feed_wall_s = 0.0;  // real time spent setting the emulated sensors
    double run_wall_s = 0.0;   // ... in run_for (the emulation running)
    double recv_wall_s = 0.0;  // ... waiting for reply bytes
  };

  explicit RenodeLink(const Config& cfg);
  RenodeLink() : RenodeLink(Config{}) {}
  ~RenodeLink();
  RenodeLink(const RenodeLink&) = delete;
  RenodeLink& operator=(const RenodeLink&) = delete;

  std::optional<bridge_motor_t> step(const bridge_sensor_t& sensor);
  double virtual_time_s() const;
  const Stats& stats() const { return stats_; }
  // A TRAJ frame to the firmware, on its own, then 1 ms of virtual time: for uploads before
  // the first step, while the firmware isn't transmitting. (In Renode, a transmit starting
  // while a frame is being received costs a received byte, so an uplink frame sent behind
  // a SENSOR frame can be damaged by the MOTOR reply.)
  void upload(const bridge_traj_t& t);
  // TELEM frames the firmware sent since the last call, oldest first.
  std::vector<bridge_telem_t> take_telemetry() { return std::exchange(telem_, {}); }

 private:
  std::vector<bridge_telem_t> telem_;
  void run_for(double seconds);
  void feed_sensors(const bridge_sensor_t& s, const std::vector<uint8_t>& uart_bytes);
  std::string monitor_command(const std::string& line);
  // Decode whatever has arrived (waiting up to wait_ms for the first byte); keeps the
  // MOTOR frame answering want_seq.
  void receive(uint32_t want_seq, int wait_ms, std::optional<bridge_motor_t>& reply);

  Config cfg_;
  Stats stats_;
  renode* renode_ = nullptr;
  int sock_ = -1, mon_ = -1;
  bridge_decoder_t dec_{};
};

}  // namespace qsim
