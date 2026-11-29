#pragma once
// Quaternion helpers. Convention: Hamilton product, q = [w, x, y, z],
// q_wb rotates body-frame vectors into the world frame: v_w = q * v_b.
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace qsim::quat {

using Quat = Eigen::Quaterniond;
using Vec3 = Eigen::Vector3d;

// Exponential map: rotation vector r = axis * angle [rad] -> unit quaternion.
inline Quat exp(const Vec3& r) {
  const double th = r.norm();
  // sin(th/2)/th, with a Taylor expansion near zero to avoid 0/0.
  const double s = th < 1e-6 ? 0.5 - th * th / 48.0 : std::sin(0.5 * th) / th;
  return Quat(std::cos(0.5 * th), s * r.x(), s * r.y(), s * r.z());
}

// Logarithm map: unit quaternion -> rotation vector with angle in [0, pi].
inline Vec3 log(Quat q) {
  if (q.w() < 0.0) q.coeffs() = -q.coeffs();  // q and -q are the same rotation
  const Vec3 v = q.vec();
  const double n = v.norm();
  if (n < 1e-9) return 2.0 * v / q.w();
  return (2.0 * std::atan2(n, q.w()) / n) * v;
}

// Kinematics: q_dot = 1/2 * q ⊗ [0, omega_b], omega_b = body angular rate.
// Returned as a (non-unit) quaternion holding the time derivative.
inline Quat derivative(const Quat& q, const Vec3& omega_b) {
  Quat dq = q * Quat(0.0, omega_b.x(), omega_b.y(), omega_b.z());
  dq.coeffs() *= 0.5;
  return dq;
}

// Smallest rotation angle [rad] between two attitudes.
inline double angle_between(const Quat& a, const Quat& b) {
  return log(a.conjugate() * b).norm();
}

// ZYX Euler angles [roll, pitch, yaw] in rad, for logging/plotting only.
inline Vec3 to_euler_zyx(const Quat& q) {
  const double w = q.w(), x = q.x(), y = q.y(), z = q.z();
  const double sp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
  return Vec3(std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)), std::asin(sp),
              std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)));
}

}  // namespace qsim::quat
