#pragma once
// 6-DOF rigid body. Frames: world ENU (z up), body FLU (x fwd, y left, z up).
#include <Eigen/Core>

#include "qsim/quat.hpp"

namespace qsim {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;

struct RigidBodyParams {
  double mass = 1.0;                                  // [kg]
  Mat3 inertia = Vec3(0.01, 0.01, 0.02).asDiagonal(); // body frame, about CoM [kg m^2]
  double gravity = 9.80665;                           // [m/s^2], acts along -z_world
};

struct State {
  Vec3 p = Vec3::Zero();         // position, world [m]
  Vec3 v = Vec3::Zero();         // velocity, world [m/s]
  Quat q = Quat::Identity();     // attitude, body -> world
  Vec3 w = Vec3::Zero();         // angular rate, body [rad/s]

  // Flat layout for the integrator: [p(3), v(3), q(w,x,y,z), w(3)].
  using Vector = Eigen::Matrix<double, 13, 1>;
  Vector pack() const;
  static State unpack(const Vector& x);
};

// Inputs held constant over one step (zero-order hold).
struct Wrench {
  Vec3 force_body = Vec3::Zero();   // e.g. rotor thrust [N]
  Vec3 torque_body = Vec3::Zero();  // about CoM [N m]
  Vec3 force_world = Vec3::Zero();  // external disturbance, e.g. wind [N]
};

class RigidBody {
 public:
  explicit RigidBody(const RigidBodyParams& params = {});

  // Continuous-time dynamics x_dot = f(x, u).
  State::Vector derivative(const State::Vector& x, const Wrench& u) const;

  // One RK4 step of length dt; quaternion is re-normalized afterwards.
  State step(const State& s, const Wrench& u, double dt) const;

  double kinetic_energy(const State& s) const;
  Vec3 angular_momentum_world(const State& s) const;

  const RigidBodyParams& params() const { return params_; }

 private:
  RigidBodyParams params_;
  Mat3 inertia_inv_;
};

}  // namespace qsim
