#pragma once
// X-configuration quadrotor: rigid body + 4 rotors with first-order motor lag + drag.
//
// Rotor layout (body FLU, viewed from above, x forward):
//
//             front (+x)
//    0 (CW)  o       o  1 (CCW)
//              x   x
//                +         +y to the left
//              x   x
//    3 (CCW) o       o  2 (CW)
//              rear
//
// Spin directions match PX4 quad-X. A CCW rotor (spinning about +z_body) pushes
// a reaction torque of -k_moment * w^2 about z_body onto the airframe.
#include <array>

#include "qsim/rigid_body.hpp"

namespace qsim {

using Vec4 = Eigen::Vector4d;
using Mat4 = Eigen::Matrix4d;

inline RigidBodyParams default_quad_body() {
  RigidBodyParams b;
  b.mass = 1.0;
  b.inertia = Vec3(0.0082, 0.0082, 0.0149).asDiagonal();
  return b;
}

struct QuadParams {
  RigidBodyParams body = default_quad_body();
  double arm_length = 0.17;        // CoM to rotor hub [m]
  double k_thrust = 6.8e-6;        // rotor thrust T = k_thrust * w^2 [N/(rad/s)^2]
  double k_moment = 1.1e-7;        // rotor drag torque Q = k_moment * w^2 [N m/(rad/s)^2]
  double motor_tau = 0.03;         // motor time constant [s]
  double rotor_speed_max = 1100.0; // [rad/s]
  Vec3 drag_linear = Vec3(0.25, 0.25, 0.10);  // rotor drag, body frame [N/(m/s)]
  double drag_quadratic = 0.02;    // airframe drag [N/(m/s)^2]
  double drag_rotational = 1e-4;   // [N m/(rad/s)]
};

struct QuadState {
  State body;
  Vec4 rotor_speed = Vec4::Zero();  // [rad/s]

  // Flat layout: [rigid body (13), rotor speeds (4)].
  using Vector = Eigen::Matrix<double, 17, 1>;
  Vector pack() const;
  static QuadState unpack(const Vector& x);
};

// External conditions, constant over a step.
struct Environment {
  Vec3 wind_world = Vec3::Zero();   // air velocity [m/s]
  Vec3 force_world = Vec3::Zero();  // extra disturbance force [N]
  // Per-rotor effectiveness (thrust and drag torque), for failures: 1 healthy, 0 dead.
  Vec4 rotor_effectiveness = Vec4::Ones();
};

class Quadrotor {
 public:
  static constexpr std::array<double, 4> kSpinDir = {-1.0, +1.0, -1.0, +1.0};  // +1 = CCW

  explicit Quadrotor(const QuadParams& params = {});

  // Advance by dt with rotor speed commands held constant (clamped to [0, max]).
  QuadState step(const QuadState& s, const Vec4& rotor_speed_cmd, double dt,
                 const Environment& env = {}) const;

  QuadState::Vector derivative(const QuadState::Vector& x, const Vec4& rotor_speed_cmd,
                               const Environment& env) const;

  // Total force/torque on the airframe from rotors, drag and disturbances.
  Wrench wrench(const State& s, const Vec4& rotor_speed, const Environment& env) const;

  // What an ideal accelerometer reads: non-gravitational acceleration in body frame.
  Vec3 specific_force(const QuadState& s, const Environment& env) const;

  // [thrust, tau_x, tau_y, tau_z] = allocation() * [f0, f1, f2, f3] (per-rotor thrust).
  const Mat4& allocation() const { return allocation_; }

  // Mixer: desired [thrust N, tau_x, tau_y, tau_z N m] -> rotor speed commands [rad/s].
  // Per-rotor thrusts are clipped to the feasible range before converting.
  Vec4 mix(const Vec4& thrust_torque) const;

  double hover_rotor_speed() const;
  Vec3 rotor_position(int i) const;

  const QuadParams& params() const { return params_; }
  const RigidBody& body() const { return body_; }

 private:
  QuadParams params_;
  RigidBody body_;
  Mat4 allocation_;
  Mat4 allocation_inv_;
};

}  // namespace qsim
