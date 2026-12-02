#include "qsim/quadrotor.hpp"

#include <cmath>

#include "qsim/rk4.hpp"

namespace qsim {

QuadState::Vector QuadState::pack() const {
  Vector x;
  x << body.pack(), rotor_speed;
  return x;
}

QuadState QuadState::unpack(const Vector& x) {
  QuadState s;
  s.body = State::unpack(x.head<13>());
  s.rotor_speed = x.tail<4>();
  return s;
}

Quadrotor::Quadrotor(const QuadParams& params) : params_(params), body_(params.body) {
  const double moment_per_thrust = params_.k_moment / params_.k_thrust;
  for (int i = 0; i < 4; ++i) {
    const Vec3 r = rotor_position(i);
    // Torque of thrust f along +z_body at r: r x [0, 0, f] = [r_y f, -r_x f, 0].
    allocation_.col(i) << 1.0, r.y(), -r.x(), -kSpinDir[i] * moment_per_thrust;
  }
  allocation_inv_ = allocation_.inverse();
}

Vec3 Quadrotor::rotor_position(int i) const {
  const double a = params_.arm_length / std::sqrt(2.0);
  static constexpr double sx[4] = {+1, +1, -1, -1};  // FL, FR, RR, RL
  static constexpr double sy[4] = {+1, -1, -1, +1};
  return Vec3(sx[i] * a, sy[i] * a, 0.0);
}

double Quadrotor::hover_rotor_speed() const {
  return std::sqrt(params_.body.mass * params_.body.gravity / (4.0 * params_.k_thrust));
}

Wrench Quadrotor::wrench(const State& s, const Vec4& rotor_speed, const Environment& env) const {
  const Vec4 f = (params_.k_thrust * rotor_speed.array().square()).cwiseProduct(env.rotor_effectiveness.array());
  const Vec4 tt = allocation_ * f;  // [thrust, tau_x, tau_y, tau_z]

  // Drag acts on velocity relative to the air, expressed in the body frame.
  const Quat q = s.q.normalized();
  const Vec3 v_rel_b = q.conjugate() * (s.v - env.wind_world);
  const Vec3 drag_b = -params_.drag_linear.cwiseProduct(v_rel_b) -
                      params_.drag_quadratic * v_rel_b.norm() * v_rel_b;

  Wrench u;
  u.force_body = Vec3(0.0, 0.0, tt(0)) + drag_b;
  u.torque_body = tt.tail<3>() - params_.drag_rotational * s.w;
  u.force_world = env.force_world;
  return u;
}

Vec3 Quadrotor::specific_force(const QuadState& s, const Environment& env) const {
  const Wrench u = wrench(s.body, s.rotor_speed, env);
  return (u.force_body + s.body.q.normalized().conjugate() * u.force_world) / params_.body.mass;
}

QuadState::Vector Quadrotor::derivative(const QuadState::Vector& x, const Vec4& rotor_speed_cmd,
                                        const Environment& env) const {
  const QuadState s = QuadState::unpack(x);
  const Vec4 cmd = rotor_speed_cmd.cwiseMax(0.0).cwiseMin(params_.rotor_speed_max);

  QuadState::Vector dx;
  dx.head<13>() = body_.derivative(x.head<13>(), wrench(s.body, s.rotor_speed, env));
  dx.tail<4>() = (cmd - s.rotor_speed) / params_.motor_tau;  // first-order motor lag
  return dx;
}

QuadState Quadrotor::step(const QuadState& s, const Vec4& rotor_speed_cmd, double dt,
                          const Environment& env) const {
  auto f = [&](double /*t*/, const QuadState::Vector& x) {
    return derivative(x, rotor_speed_cmd, env);
  };
  QuadState out = QuadState::unpack(rk4_step(s.pack(), 0.0, dt, f));
  out.body.q.normalize();
  return out;
}

Vec4 Quadrotor::mix(const Vec4& thrust_torque) const {
  const double f_max = params_.k_thrust * params_.rotor_speed_max * params_.rotor_speed_max;
  const Vec4 f = (allocation_inv_ * thrust_torque).cwiseMax(0.0).cwiseMin(f_max);
  return (f / params_.k_thrust).cwiseSqrt();
}

}  // namespace qsim
