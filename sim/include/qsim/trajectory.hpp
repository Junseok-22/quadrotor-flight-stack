#pragma once
// Position references for the closed-loop sim, plus the body-rate feed-forward they
// imply through differential flatness.
#include <functional>

#include "qr_traj.h"
#include "qsim/rigid_body.hpp"

namespace qsim {

struct RefSample {
  Vec3 p = Vec3::Zero();
  Vec3 v = Vec3::Zero();
  Vec3 a = Vec3::Zero();
  double yaw = 0.0;
};

using RefFn = std::function<RefSample(double t)>;

// Constant position (hover / step target).
RefFn hold(const Vec3& p, double yaw = 0.0);

// Figure-8 (lemniscate of Gerono) in the horizontal plane around `center`:
//   x = ax sin(w t),  y = ay sin(2 w t),  w = 2 pi / period
// Starts at the center with velocity (ax w, 2 ay w, 0) and zero acceleration.
RefFn figure8(const Vec3& center, double ax, double ay, double period);

// A piecewise-polynomial trajectory (qr_traj, the vehicle's own evaluator) flown from
// `origin`: the reference starts there.
RefFn traj_ref(const qr_traj_t& tr, const Vec3& origin);

// Desired attitude for a reference sample: body z along a + g e3, heading = yaw.
Mat3 flat_attitude(const RefSample& r, double gravity);

// Body rate and its derivative (desired body frame) along the reference, from central
// differences of the flat attitude. Exact up to O(h^2); the reference is analytic so
// there is no noise to amplify.
void flat_body_rates(const RefFn& ref, double t, double gravity, Vec3& omega, Vec3& omega_dot,
                     double h = 1e-3);

}  // namespace qsim
