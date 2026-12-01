#include "qsim/trajectory.hpp"

#include <cmath>
#include <numbers>

namespace qsim {

namespace {

Vec3 vee(const Mat3& S) { return Vec3(S(2, 1), S(0, 2), S(1, 0)); }

Vec3 body_rate(const RefFn& ref, double t, double g, double h) {
  const Mat3 R = flat_attitude(ref(t), g);
  const Mat3 R_dot = (flat_attitude(ref(t + h), g) - flat_attitude(ref(t - h), g)) / (2.0 * h);
  const Mat3 S = R.transpose() * R_dot;          // = hat(omega), up to O(h^2)
  return vee(0.5 * (S - S.transpose()));          // keep the skew part
}

}  // namespace

RefFn hold(const Vec3& p, double yaw) {
  return [p, yaw](double) {
    RefSample r;
    r.p = p;
    r.yaw = yaw;
    return r;
  };
}

RefFn traj_ref(const qr_traj_t& tr, const Vec3& origin) {
  return [tr, origin](double t) {
    float p[3], v[3], a[3];
    qr_traj_eval(&tr, static_cast<float>(t), p, v, a);
    RefSample r;
    r.p = origin + Vec3(p[0], p[1], p[2]);
    r.v = Vec3(v[0], v[1], v[2]);
    r.a = Vec3(a[0], a[1], a[2]);
    return r;
  };
}

RefFn figure8(const Vec3& center, double ax, double ay, double period) {
  const double w = 2.0 * std::numbers::pi / period;
  return [=](double t) {
    const double s1 = std::sin(w * t), c1 = std::cos(w * t);
    const double s2 = std::sin(2 * w * t), c2 = std::cos(2 * w * t);
    RefSample r;
    r.p = center + Vec3(ax * s1, ay * s2, 0.0);
    r.v = Vec3(ax * w * c1, 2 * ay * w * c2, 0.0);
    r.a = Vec3(-ax * w * w * s1, -4 * ay * w * w * s2, 0.0);
    return r;
  };
}

Mat3 flat_attitude(const RefSample& r, double gravity) {
  const Vec3 b3 = (r.a + Vec3(0, 0, gravity)).normalized();
  const Vec3 b1c(std::cos(r.yaw), std::sin(r.yaw), 0.0);
  const Vec3 b2 = b3.cross(b1c).normalized();
  Mat3 R;
  R.col(0) = b2.cross(b3);
  R.col(1) = b2;
  R.col(2) = b3;
  return R;
}

void flat_body_rates(const RefFn& ref, double t, double gravity, Vec3& omega, Vec3& omega_dot,
                     double h) {
  omega = body_rate(ref, t, gravity, h);
  omega_dot = (body_rate(ref, t + h, gravity, h) - body_rate(ref, t - h, gravity, h)) / (2.0 * h);
}

}  // namespace qsim
