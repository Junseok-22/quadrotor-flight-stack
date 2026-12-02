#include "qsim/closed_loop.hpp"

#include <algorithm>
#include <cmath>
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
      sensor_params_(cfg.sensors ? *cfg.sensors : cfg.ideal_sensors ? SensorParams::ideal() : SensorParams{}),
      sensors_(sensor_params_, cfg.seed, cfg.dt),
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
  if (cfg.estimate) ekf_ = std::make_unique<qr_ekf_t>();
  qr_fdi_config_t fc;
  qr_fdi_config_default(&fc);  // the design model (as on the vehicle), not the plant flown
  fc.dt = static_cast<float>(cfg.dt);
  qr_fdi_init(&fdi_, &fc, static_cast<float>(quad_.hover_rotor_speed()));
}

namespace {

// Measurement sigmas never zero (ideal sensors): the scalar updates divide by h P h^T + r.
float floor_sigma(double s) { return static_cast<float>(std::max(s, 1e-3)); }

}  // namespace

// Before the flight: the vehicle on its start attitude, unaccelerated (the accelerometer
// reading gravity), arriving at its start point at t = 0 at its start velocity: held still
// on the launch pad for a start from rest, or in straight, level flight for a moving start
// (a jump from rest to the start velocity would be no flight at all, and the filter would
// rightly refuse the GPS that followed it). The sensors and the filter run throughout; the
// sensors' tick count restarts with the flight, so warm-up lengths are whole GPS periods.
// Home is then the converged estimate of the start point.
void ClosedLoop::estimator_warmup() {
  State pre = state_.body;
  pre.w.setZero();
  const Vec3 f = pre.q.conjugate() * Vec3(0, 0, quad_.params().body.gravity);
  const auto n = static_cast<std::uint64_t>(std::lround(cfg_.estimator_warmup / cfg_.dt / 100.0)) * 100;
  for (std::uint64_t k = 0; k < n; ++k) {
    const double t = (static_cast<double>(k) - static_cast<double>(n)) * cfg_.dt;
    pre.p = state_.body.p + t * state_.body.v;
    estimator_tick(sensors_.update(k, Truth{t, pre, f}));
  }
  if (ekf_ready_) home_offset_ = Vec3(ekf_->x.p[0], ekf_->x.p[1], ekf_->x.p[2]) - state_.body.p;
}

void ClosedLoop::estimator_tick(const SensorOutput& meas) {
  const SensorParams& sp = sensor_params_;
  float g[3], a[3];
  to_f3(meas.imu->gyro, g);
  to_f3(meas.imu->accel, a);
  if (!ekf_ready_) {
    if (!meas.gps || !meas.mag) return;
    const qr_ekf_params_t prm = ekf_params_for(sp, true, 5.0f);
    qr_ekf_nominal_t x0{};
    float mag[3];
    to_f3(meas.mag->field_ut, mag);
    qr_ekf_align(a, mag, prm.mag_field, x0.q);
    to_f3(meas.gps->pos, x0.p);
    to_f3(meas.gps->vel, x0.v);
    float sigma0[QR_EKF_N] = {};
    for (int i = 0; i < 3; ++i) {
      sigma0[QR_EKF_P + i] = floor_sigma(std::hypot(sp.gps.pos_noise(i), sp.gps.pos_drift_sigma(i)));
      sigma0[QR_EKF_V + i] = floor_sigma(sp.gps.vel_noise(i));
      sigma0[QR_EKF_BA + i] = floor_sigma(sp.imu.accel_bias_initial);
      sigma0[QR_EKF_BG + i] = floor_sigma(sp.imu.gyro_bias_initial);
      sigma0[QR_EKF_DG + i] = prm.gps_drift_sigma[i];
    }
    sigma0[QR_EKF_TH] = sigma0[QR_EKF_TH + 1] = 0.035f;  // 2 deg: alignment while flying
    sigma0[QR_EKF_TH + 2] = 0.05f;                       // 3 deg
    sigma0[QR_EKF_DB] = prm.baro_drift_sigma;
    qr_ekf_init(ekf_.get(), &prm, &x0, sigma0);
    // The fix is p + d_g + n and the drift estimate starts at 0, so the initial position
    // error is -(d_g + n): exactly anti-correlated with the drift's error.
    for (int i = 0; i < 3; ++i) {
      const float c = -prm.gps_drift_sigma[i] * prm.gps_drift_sigma[i];
      ekf_->P[(QR_EKF_P + i) * QR_EKF_N + QR_EKF_DG + i] = c;
      ekf_->P[(QR_EKF_DG + i) * QR_EKF_N + QR_EKF_P + i] = c;
    }
    qr_ekf_predict(ekf_.get(), g, a, static_cast<float>(cfg_.dt));  // stores the first sample
    ekf_ready_ = true;
    return;
  }
  qr_ekf_t* f = ekf_.get();
  qr_ekf_predict(f, g, a, static_cast<float>(cfg_.dt));
  if (meas.baro) {
    qr_ekf_update_baro(f, static_cast<float>(meas.baro->altitude_m), floor_sigma(sp.baro.noise));
  }
  if (meas.mag) {
    float b[3];
    to_f3(meas.mag->field_ut, b);
    qr_ekf_update_mag(f, b, floor_sigma(sp.mag.noise));
  }
  if (meas.gps) {
    float pos[3], vel[3], ps[3], vs[3];
    to_f3(meas.gps->pos, pos);
    to_f3(meas.gps->vel, vel);
    for (int i = 0; i < 3; ++i) {
      ps[i] = floor_sigma(sp.gps.pos_noise(i));
      vs[i] = floor_sigma(sp.gps.vel_noise(i));
    }
    qr_ekf_update_gps(f, pos, vel, static_cast<float>(meas.gps->t_arrival - meas.gps->t_valid), ps, vs);
  }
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
  if (cfg_.estimate && tick_ == 0) estimator_warmup();
  const Truth truth{t, state_.body, quad_.specific_force(state_, env)};
  const SensorOutput meas = sensors_.update(tick_, truth);

  float q[4], p[3], v[3], gyro[3];
  to_f4(state_.body.q, q);
  to_f3(state_.body.p, p);
  to_f3(state_.body.v, v);
  to_f3(meas.imu->gyro, gyro);  // IMU runs every tick
  if (cfg_.estimate) {
    estimator_tick(meas);
    if (ekf_ready_) {
      const qr_ekf_nominal_t& x = ekf_->x;
      std::copy(x.q, x.q + 4, q);
      std::copy(x.p, x.p + 3, p);
      std::copy(x.v, x.v + 3, v);
      for (int i = 0; i < 3; ++i) gyro[i] -= x.bg[i];
    }
  }

  // Rotor command computed last tick is applied over this tick.
  rotor_active_ = rotor_pending_;
  {
    float g[3], u[4];
    to_f3(meas.imu->gyro, g);  // raw: a gyro bias cancels in the detector's window
    for (int i = 0; i < 4; ++i) u[i] = static_cast<float>(rotor_active_(i));
    qr_fdi_step(&fdi_, g, u);
  }
  float w[4];
  const bool pos_tick = tick_ % static_cast<std::uint64_t>(cfg_.pos_divider) == 0;

  qr_ref_t r{};
  if (cfg_.controller != Controller::Attitude) {
    ref_sample_ = ref_(t);
    to_f3(ref_sample_.p + home_offset_, r.p);  // zero unless flying on the estimate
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
