#pragma once
// Wind field for scenario tests: steady mean wind + Dryden turbulence + discrete gusts.
//
// Turbulence follows the MIL-F-8785C Dryden model, low-altitude form (10 ft < h < 1000 ft).
// The components are generated in mean-wind axes (u along the horizontal mean wind, v to
// its left, w up). Frozen-turbulence time scales are T = L / V, where V is the airspeed:
//   u:     H_u(s) = sigma_u sqrt(2 L_u / (pi V)) / (1 + T_u s)
//   v, w:  H(s)   = sigma sqrt(L / (pi V)) (1 + sqrt(3) T s) / (1 + T s)^2
//   L_w = h,  L_u = L_v = h / (0.177 + 0.000823 h)^1.2                  (h, L in ft)
//   sigma_w = 0.1 W20,  sigma_u = sigma_v = sigma_w / (0.177 + 0.000823 h)^0.4
// W20 is the wind speed at 20 ft: 15 kt light, 30 kt moderate, 45 kt severe.
//
// Discretisation: u is an exact first-order Gauss-Markov process. v and w realise the
// second-order filter as  y = (sqrt(3) x1 + (1 - sqrt(3)) x2) / sqrt(2)  with x1 a
// unit-variance Gauss-Markov process and x2 = x1 / (1 + T s) (x1 held over a step,
// error O(dt / T)). Both start from their stationary distribution, so a run begins in
// developed turbulence.
//
// Discrete gusts use the MIL-F-8785C "1 - cosine" shape, ramped up over `rise`, held,
// then ramped back down the same way.
#include <cstdint>
#include <vector>

#include "qsim/rigid_body.hpp"
#include "qsim/sensors.hpp"

namespace qsim {

// W20 for the MIL-F-8785C intensity levels (15 / 30 / 45 kt) [m/s].
inline constexpr double kW20Light = 7.72;
inline constexpr double kW20Moderate = 15.43;
inline constexpr double kW20Severe = 23.15;

struct Gust {
  double t_start = 0.0;           // [s]
  double rise = 0.5;              // 1 - cosine ramp time [s]
  double hold = 2.0;              // time at full amplitude [s]
  Vec3 amplitude = Vec3::Zero();  // world [m/s]

  Vec3 at(double t) const;
};

struct WindParams {
  Vec3 mean = Vec3::Zero();  // steady wind, world [m/s]
  double w20 = 0.0;          // turbulence intensity (wind at 20 ft) [m/s]; 0 = none
  std::vector<Gust> gusts;
};

struct DrydenScales {
  double sigma_u, sigma_w;  // [m/s]  (sigma_v = sigma_u)
  double L_u, L_w;          // [m]    (L_v = L_u)
};
DrydenScales dryden_scales(double altitude_m, double w20);

class WindModel {
 public:
  WindModel(const WindParams& p, std::uint64_t seed, double dt);

  // Advance one step at the vehicle's position/velocity; returns the air velocity there.
  Vec3 step(double t, const Vec3& position, const Vec3& velocity);

  const Vec3& turbulence() const { return turb_; }  // latest turbulence part, world
  const WindParams& params() const { return p_; }

 private:
  WindParams p_;
  Rng rng_;
  double dt_;
  Mat3 axes_;          // columns: u, v, w directions in the world frame
  double xu_ = 0.0;    // unit-variance states
  double xv_[2] = {0.0, 0.0}, xw_[2] = {0.0, 0.0};
  Vec3 turb_ = Vec3::Zero();
};

}  // namespace qsim
