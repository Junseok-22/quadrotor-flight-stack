#pragma once
// Classic 4th-order Runge-Kutta step for x' = f(t, x).
// Vec: any type with Vec + double * Vec (Eigen vectors, double).

namespace qsim {

template <class Vec, class F>
Vec rk4_step(const Vec& x, double t, double h, F&& f) {
  const Vec k1 = f(t, x);
  const Vec x2 = x + (0.5 * h) * k1;
  const Vec k2 = f(t + 0.5 * h, x2);
  const Vec x3 = x + (0.5 * h) * k2;
  const Vec k3 = f(t + 0.5 * h, x3);
  const Vec x4 = x + h * k3;
  const Vec k4 = f(t + h, x4);
  return x + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

}  // namespace qsim
