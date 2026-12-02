#pragma once
// Quadrotor + sensors + a C flight controller (control/), stepped at the sim rate.
//
// Controllers:
//   Attitude   attitude setpoint -> attitude P (250 Hz) -> rate PID (1 kHz)
//   Cascaded   position P / velocity PI (50 Hz) -> attitude P -> rate PID
//   Geometric  SE(3) controller: force + desired attitude (50 Hz), SO(3) torque law (1 kHz)
//
// Loop timing mirrors what the MATLAB design assumed: a rotor command is applied one
// tick after the gyro sample it used; a cascaded rate setpoint becomes active one
// attitude period after its attitude sample. Position-loop outputs apply immediately
// and are held for the 20 ms period.
//
// Attitude, position and velocity come from ground truth, or with `estimate` from the
// error-state EKF (estimation/) running on the sensor models; body rates come from the
// gyro model (less the EKF's gyro bias estimate when estimating). In Attitude mode the
// collective thrust is the hover thrust divided by the true tilt.
#include <cstdint>
#include <memory>
#include <optional>

#include "qr_ctrl.h"
#include "qr_ekf.h"
#include "qr_fdi.h"
#include "qr_geom.h"
#include "qr_math.h"
#include "qr_pos.h"
#include "qsim/quadrotor.hpp"
#include "qsim/sensors.hpp"
#include "qsim/trajectory.hpp"

namespace qsim {

enum class Controller { Attitude, Cascaded, Geometric };

struct ClosedLoopConfig {
  bool ideal_sensors = false;
  std::uint64_t seed = 1;
  double dt = 1e-3;                    // sim tick = rate-loop period
  int att_divider = 4;                 // cascaded attitude loop every N ticks (250 Hz)
  int pos_divider = 20;                // position loops every N ticks (50 Hz)
  Controller controller = Controller::Attitude;
  bool omega_feedforward = true;       // geometric: reference body-rate feed-forward
  // Fly on the EKF's estimate. The filter starts at the first tick with a GPS fix and a
  // magnetometer sample: attitude aligned from the accelerometer and magnetometer,
  // position and velocity from the fix. As in a real autopilot, the reference is then
  // flown relative to home, the estimate at that moment: the GPS's drift at start-up,
  // common to home and every later fix, cancels (reference() stays in world coordinates).
  bool estimate = false;
  // Before the flight the filter runs this long with the vehicle held still at its start
  // point (on the launch pad): it converges, then home is set. 0: start in the air.
  double estimator_warmup = 5.0;  // [s]
  // The sensor models flown, when set (failures, e.g. GPS outages); else the defaults, or
  // ideal sensors with ideal_sensors.
  std::optional<SensorParams> sensors;
};

// Filter parameters matching a sensor model. model_drifts false treats the GPS and
// barometer drifts as white noise (an ablation; see docs/ekf.md).
qr_ekf_params_t ekf_params_for(const SensorParams& s, bool model_drifts, float gate_sigma);

class ClosedLoop {
 public:
  explicit ClosedLoop(const ClosedLoopConfig& cfg = {}, const QuadParams& params = {});

  void set_attitude_setpoint(const Quat& q_sp);  // Attitude mode
  void set_reference(RefFn ref);                 // Cascaded / Geometric
  // Put the vehicle on the reference at t = 0 (position and velocity, level, hovering).
  void start_on_reference();

  void step(const Environment& env = {});

  double time() const { return static_cast<double>(tick_) * cfg_.dt; }
  const QuadState& state() const { return state_; }
  QuadState& state() { return state_; }
  const RefSample& reference() const { return ref_sample_; }  // as used on the last step
  RefSample reference_at(double t) const { return ref_(t); }  // e.g. at time(), for scoring
  Vec3 rate_setpoint() const;
  Vec3 torque_command() const;
  double thrust_command() const { return thrust_; }
  Vec3 force_setpoint() const;  // desired world force from the position loop [N]
  const Vec4& rotor_command() const { return rotor_active_; }
  bool mixer_saturated() const;
  bool force_limited() const;
  const Quadrotor& quad() const { return quad_; }
  // The estimator, once started (estimate mode); null otherwise.
  const qr_ekf_t* ekf() const { return ekf_ready_ ? ekf_.get() : nullptr; }
  const SensorSuite& sensors() const { return sensors_; }
  const Vec3& home_offset() const { return home_offset_; }
  // Rotor failure detection (control/qr_fdi), running on the gyro and the commands.
  const qr_fdi_t& fdi() const { return fdi_; }

 private:
  void attitude_tick(const float q[4]);
  void estimator_tick(const SensorOutput& meas);
  void estimator_warmup();

  ClosedLoopConfig cfg_;
  Quadrotor quad_;
  SensorParams sensor_params_;
  SensorSuite sensors_;
  std::unique_ptr<qr_ekf_t> ekf_;
  bool ekf_ready_ = false;
  Vec3 home_offset_ = Vec3::Zero();  // home estimate - launch point (estimate mode)
  qr_fdi_t fdi_{};
  qr_ctrl_t ctrl_{};
  qr_pos_t pos_{};
  qr_geom_t geom_{};
  QuadState state_;
  RefFn ref_;
  RefSample ref_sample_;
  std::uint64_t tick_ = 0;
  float q_sp_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  float force_sp_[3] = {0.0f, 0.0f, 0.0f};
  float rate_sp_pending_[3] = {0.0f, 0.0f, 0.0f};
  double thrust_ = 0.0;
  Vec4 rotor_pending_, rotor_active_;
};

}  // namespace qsim
