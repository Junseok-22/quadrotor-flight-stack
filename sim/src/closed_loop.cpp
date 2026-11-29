#include "qsim/closed_loop.hpp"

#include <algorithm>
#include <utility>

namespace qsim {

namespace {

void to_f3(const Vec3& v, float out[3]) {
  for (int i = 0; i < 3; ++i) out[i] = static_cast<float>(v(i));
}

void to_f4(const Quat& q, float out[4]) {
  out[0] = static_cast<float>(q.w());
  out[1] = static_cast<float>(q.x());
  out[2] = static_cast<float>(q.y());
  out[3] = static_cast<float>(q.z());
}

}  // namespace

ClosedLoop::ClosedLoop(const ClosedLoopConfig& cfg, const QuadParams& params)
    : cfg_(cfg),
      quad_(params),
      sensors_(cfg.ideal_sensors ? SensorParams::ideal() : SensorParams{}, cfg.seed, cfg.dt),
      ref_(hold(Vec3::Zero())) {
  qr_ctrl_config_t c;
  qr_ctrl_config_default(&c);
  c.dt_rate = static_cast<float>(cfg.dt);
  qr_ctrl_init(&ctrl_, &c);

  qr_pos_config_t pc;
  qr_pos_config_default(&pc);
  pc.dt = static_cast<float>(cfg.dt * cfg.pos_divider);
  qr_pos_init(&pos_, &pc);

  qr_geom_config_t gc;
  qr_geom_config_default(&gc);
  gc.dt_pos = pc.dt;
  gc.dt_att = static_cast<float>(cfg.dt);
  gc.omega_ff = cfg.omega_feedforward;
  qr_geom_init(&geom_, &gc);

  state_.rotor_speed.setConstant(quad_.hover_rotor_speed());
  rotor_pending_ = rotor_active_ = state_.rotor_speed;
  thrust_ = params.body.mass * params.body.gravity;
}

void ClosedLoop::set_attitude_setpoint(const Quat& q_sp) { to_f4(q_sp.normalized(), q_sp_); }

void ClosedLoop::set_reference(RefFn ref) { ref_ = std::move(ref); }

void ClosedLoop::start_on_reference() {
  const RefSample r = ref_(time());
  state_.body.p = r.p;
  state_.body.v = r.v;
}

void ClosedLoop::attitude_tick(const float q[4]) {
  // The setpoint computed last attitude period becomes active now.
  if (tick_ % static_cast<std::uint64_t>(cfg_.att_divider) == 0) {
    qr_ctrl_set_rate_setpoint(&ctrl_, rate_sp_pending_);
    qr_att_rate_setpoint(ctrl_.cfg.att_kp, ctrl_.cfg.rate_limit, q, q_sp_, rate_sp_pending_);
  }
}

void ClosedLoop::step(const Environment& env) {
  const double t = time();
  const Truth truth{t, state_.body, quad_.specific_force(state_, env)};
  const SensorOutput meas = sensors_.update(tick_, truth);

  float q[4], p[3], v[3], gyro[3];
  to_f4(state_.body.q, q);
  to_f3(state_.body.p, p);
  to_f3(state_.body.v, v);
  to_f3(meas.imu->gyro, gyro);  // IMU runs every tick

  // Rotor command computed last tick is applied over this tick.
  rotor_active_ = rotor_pending_;
  float w[4];
  const bool pos_tick = tick_ % static_cast<std::uint64_t>(cfg_.pos_divider) == 0;

  qr_ref_t r{};
  if (cfg_.controller != Controller::Attitude) {
    ref_sample_ = ref_(t);
    to_f3(ref_sample_.p, r.p);
    to_f3(ref_sample_.v, r.v);
    to_f3(ref_sample_.a, r.a);
    r.yaw = static_cast<float>(ref_sample_.yaw);
    if (cfg_.controller == Controller::Geometric && cfg_.omega_feedforward) {
      Vec3 om, om_dot;
      flat_body_rates(ref_, t, quad_.params().body.gravity, om, om_dot);
      to_f3(om, r.omega);
      to_f3(om_dot, r.omega_dot);
    }
  }

  switch (cfg_.controller) {
    case Controller::Attitude: {
      attitude_tick(q);
      const auto& bp = quad_.params().body;
      const double tilt = std::max(state_.body.q.toRotationMatrix()(2, 2), 0.5);
      thrust_ = bp.mass * bp.gravity / tilt;
      qr_ctrl_rate_step(&ctrl_, gyro, static_cast<float>(thrust_), w);
      break;
    }
    case Controller::Cascaded: {
      if (pos_tick) qr_pos_update(&pos_, &r, p, v, force_sp_, q_sp_);
      attitude_tick(q);
      thrust_ = std::clamp(qr_thrust_along_body_z(force_sp_, q), pos_.cfg.thrust_min,
                           pos_.cfg.thrust_max);
      qr_ctrl_rate_step(&ctrl_, gyro, static_cast<float>(thrust_), w);
      break;
    }
    case Controller::Geometric: {
      if (pos_tick) qr_geom_position_step(&geom_, &r, p, v);
      qr_geom_attitude_step(&geom_, &r, q, gyro, w);
      thrust_ = geom_.thrust;
      break;
    }
  }
  rotor_pending_ = Vec4(w[0], w[1], w[2], w[3]);

  state_ = quad_.step(state_, rotor_active_, cfg_.dt, env);
  ++tick_;
}

Vec3 ClosedLoop::rate_setpoint() const {
  return Vec3(ctrl_.rate_sp[0], ctrl_.rate_sp[1], ctrl_.rate_sp[2]);
}

Vec3 ClosedLoop::torque_command() const {
  const float* tq = cfg_.controller == Controller::Geometric ? geom_.torque : ctrl_.torque_cmd;
  return Vec3(tq[0], tq[1], tq[2]);
}

Vec3 ClosedLoop::force_setpoint() const {
  const float* f = cfg_.controller == Controller::Geometric ? geom_.force_sp : force_sp_;
  return Vec3(f[0], f[1], f[2]);
}

bool ClosedLoop::mixer_saturated() const {
  return cfg_.controller == Controller::Geometric ? geom_.mixer_saturated : ctrl_.saturated;
}

bool ClosedLoop::force_limited() const {
  return cfg_.controller == Controller::Geometric ? geom_.force_limited : pos_.saturated;
}

}  // namespace qsim
