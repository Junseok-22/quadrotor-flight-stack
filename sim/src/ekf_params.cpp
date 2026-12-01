#include "qsim/closed_loop.hpp"

namespace qsim {

namespace {

void to_f(const Vec3& v, float out[3]) {
  for (int i = 0; i < 3; ++i) out[i] = static_cast<float>(v(i));
}

}  // namespace

qr_ekf_params_t ekf_params_for(const SensorParams& s, bool model_drifts, float gate_sigma) {
  qr_ekf_params_t p{};
  p.gyro_noise = static_cast<float>(s.imu.gyro_noise_density);
  p.accel_noise = static_cast<float>(s.imu.accel_noise_density);
  p.gyro_bias_rw = static_cast<float>(s.imu.gyro_bias_random_walk);
  p.accel_bias_rw = static_cast<float>(s.imu.accel_bias_random_walk);
  p.gravity = static_cast<float>(QuadParams{}.body.gravity);
  if (model_drifts) {
    to_f(s.gps.pos_drift_sigma, p.gps_drift_sigma);
    p.gps_drift_tau = static_cast<float>(s.gps.pos_drift_tau);
    p.baro_drift_sigma = static_cast<float>(s.baro.drift_sigma);
    p.baro_drift_tau = static_cast<float>(s.baro.drift_tau);
  }
  to_f(s.mag.field_world, p.mag_field);
  p.gate_sigma = gate_sigma;
  return p;
}

}  // namespace qsim
