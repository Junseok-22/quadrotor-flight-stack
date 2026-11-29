#pragma once
// Quadrotor + sensors + the C flight controller (control/), stepped at the sim rate.
//
// Loop timing mirrors what the MATLAB design assumed:
//   rate loop (every tick):  gyro sampled at tick k -> rotor command applied from tick k+1
//   attitude loop (every N): attitude sampled at tick k -> rate setpoint active from k+N
// Attitude comes from ground truth until the estimator exists; the collective thrust
// is the hover thrust divided by the true tilt (no altitude loop yet).
#include <cstdint>

#include "qr_ctrl.h"
#include "qsim/quadrotor.hpp"
#include "qsim/sensors.hpp"

namespace qsim {

struct ClosedLoopConfig {
  bool ideal_sensors = false;
  std::uint64_t seed = 1;
  double dt = 1e-3;     // sim tick = rate-loop period
  int att_divider = 4;  // attitude loop every N ticks (250 Hz)
};

class ClosedLoop {
 public:
  explicit ClosedLoop(const ClosedLoopConfig& cfg = {}, const QuadParams& params = {});

  void set_attitude_setpoint(const Quat& q_sp) { q_sp_ = q_sp.normalized(); }
  void step(const Environment& env = {});

  double time() const { return static_cast<double>(tick_) * cfg_.dt; }
  const QuadState& state() const { return state_; }
  QuadState& state() { return state_; }
  Vec3 rate_setpoint() const;
  Vec3 torque_command() const;
  const Vec4& rotor_command() const { return rotor_active_; }
  bool mixer_saturated() const { return ctrl_.saturated; }
  const Quadrotor& quad() const { return quad_; }

 private:
  ClosedLoopConfig cfg_;
  Quadrotor quad_;
  SensorSuite sensors_;
  qr_ctrl_t ctrl_{};
  QuadState state_;
  Quat q_sp_ = Quat::Identity();
  std::uint64_t tick_ = 0;
  float rate_sp_pending_[3] = {0.0f, 0.0f, 0.0f};
  Vec4 rotor_pending_, rotor_active_;
};

}  // namespace qsim
