#include "qsim/closed_loop.hpp"

#include <algorithm>

namespace qsim {

ClosedLoop::ClosedLoop(const ClosedLoopConfig& cfg, const QuadParams& params)
    : cfg_(cfg),
      quad_(params),
      sensors_(cfg.ideal_sensors ? SensorParams::ideal() : SensorParams{}, cfg.seed, cfg.dt) {
  qr_ctrl_config_t c;
  qr_ctrl_config_default(&c);
  c.dt_rate = static_cast<float>(cfg.dt);
  qr_ctrl_init(&ctrl_, &c);

  state_.rotor_speed.setConstant(quad_.hover_rotor_speed());
  rotor_pending_ = rotor_active_ = state_.rotor_speed;
}

void ClosedLoop::step(const Environment& env) {
  const Truth truth{time(), state_.body, quad_.specific_force(state_, env)};
  const SensorOutput meas = sensors_.update(tick_, truth);

  // Attitude loop: the setpoint computed last period becomes active now.
  if (tick_ % static_cast<std::uint64_t>(cfg_.att_divider) == 0) {
    qr_ctrl_set_rate_setpoint(&ctrl_, rate_sp_pending_);
    const Quat& q = state_.body.q;
    const float qf[4] = {static_cast<float>(q.w()), static_cast<float>(q.x()),
                         static_cast<float>(q.y()), static_cast<float>(q.z())};
    const float qs[4] = {static_cast<float>(q_sp_.w()), static_cast<float>(q_sp_.x()),
                         static_cast<float>(q_sp_.y()), static_cast<float>(q_sp_.z())};
    qr_att_rate_setpoint(ctrl_.cfg.att_kp, ctrl_.cfg.rate_limit, qf, qs, rate_sp_pending_);
  }

  // Rate loop: the rotor command computed last tick is applied over this tick.
  rotor_active_ = rotor_pending_;
  const Vec3& g = meas.imu->gyro;  // IMU runs every tick
  const float gyro[3] = {static_cast<float>(g.x()), static_cast<float>(g.y()),
                         static_cast<float>(g.z())};
  const auto& bp = quad_.params().body;
  const double tilt = std::max(state_.body.q.toRotationMatrix()(2, 2), 0.5);
  const auto thrust = static_cast<float>(bp.mass * bp.gravity / tilt);
  float w[4];
  qr_ctrl_rate_step(&ctrl_, gyro, thrust, w);
  rotor_pending_ = Vec4(w[0], w[1], w[2], w[3]);

  state_ = quad_.step(state_, rotor_active_, cfg_.dt, env);
  ++tick_;
}

Vec3 ClosedLoop::rate_setpoint() const {
  return Vec3(ctrl_.rate_sp[0], ctrl_.rate_sp[1], ctrl_.rate_sp[2]);
}

Vec3 ClosedLoop::torque_command() const {
  return Vec3(ctrl_.torque_cmd[0], ctrl_.torque_cmd[1], ctrl_.torque_cmd[2]);
}

}  // namespace qsim
