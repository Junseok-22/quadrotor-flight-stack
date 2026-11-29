#include "qsim/rigid_body.hpp"

#include "qsim/rk4.hpp"

namespace qsim {

State::Vector State::pack() const {
  Vector x;
  x << p, v, q.w(), q.x(), q.y(), q.z(), w;
  return x;
}

State State::unpack(const Vector& x) {
  State s;
  s.p = x.segment<3>(0);
  s.v = x.segment<3>(3);
  s.q = Quat(x(6), x(7), x(8), x(9));  // not normalized: RK4 stages may drift slightly
  s.w = x.segment<3>(10);
  return s;
}

RigidBody::RigidBody(const RigidBodyParams& params)
    : params_(params), inertia_inv_(params.inertia.inverse()) {}

State::Vector RigidBody::derivative(const State::Vector& x, const Wrench& u) const {
  const State s = State::unpack(x);
  const Mat3 R = s.q.normalized().toRotationMatrix();
  const Mat3& J = params_.inertia;

  const Vec3 p_dot = s.v;
  const Vec3 v_dot = (R * u.force_body + u.force_world) / params_.mass -
                     Vec3(0.0, 0.0, params_.gravity);
  const Quat q_dot = quat::derivative(s.q, s.w);
  const Vec3 w_dot = inertia_inv_ * (u.torque_body - s.w.cross(J * s.w));  // Euler's equations

  State::Vector dx;
  dx << p_dot, v_dot, q_dot.w(), q_dot.x(), q_dot.y(), q_dot.z(), w_dot;
  return dx;
}

State RigidBody::step(const State& s, const Wrench& u, double dt) const {
  auto f = [&](double /*t*/, const State::Vector& x) { return derivative(x, u); };
  State out = State::unpack(rk4_step(s.pack(), 0.0, dt, f));
  out.q.normalize();
  return out;
}

double RigidBody::kinetic_energy(const State& s) const {
  return 0.5 * params_.mass * s.v.squaredNorm() + 0.5 * s.w.dot(params_.inertia * s.w);
}

Vec3 RigidBody::angular_momentum_world(const State& s) const {
  return s.q * (params_.inertia * s.w);
}

}  // namespace qsim
