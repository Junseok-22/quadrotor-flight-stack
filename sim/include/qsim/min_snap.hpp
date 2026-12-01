#pragma once
// Minimum-snap trajectories through waypoints (Mellinger & Kumar, 2011), planned on the
// ground and flown by the vehicle's position loop (control/include/qr_traj.h).
//
// Per axis, segment i is a 7th-order polynomial in normalized time tau = (t - t_i) / T_i:
//   p_i(t) = sum_k c_ik tau^k,   k = 0..7
// minimizing the integrated squared snap, sum_i int (d^4 p_i / dt^4)^2 dt, subject to
//   - passing through every waypoint (both ends of every segment)
//   - continuity of velocity, acceleration, jerk and snap at every interior waypoint
//   - rest-to-rest ends (velocity, acceleration, jerk zero), or for a periodic
//     trajectory, the same continuity across the wrap from the last waypoint to the first.
// This is an equality-constrained QP: solved exactly through its KKT system.
//
// Speed and acceleration limits: the segment times start from distance / nominal speed,
// then all scale by one factor s. In normalized time the optimal coefficients don't
// change with a uniform scaling, so velocity scales by 1/s and acceleration by 1/s^2
// exactly: s is the smallest factor that meets both limits.
#include <array>
#include <vector>

#include "qr_traj.h"
#include "qsim/rigid_body.hpp"

namespace qsim {

struct MinSnapConfig {
  bool periodic = false;       // closed: the last waypoint connects back to the first
  double nominal_speed = 1.0;  // initial time allocation: segment length / this [m/s]
  double max_speed = 0.0;      // per-axis limit [m/s] (0: none)
  double max_accel = 0.0;      // per-axis limit [m/s^2] (0: none)
};

struct MinSnapTrajectory {
  std::vector<double> T;                        // segment durations [s]
  std::vector<std::array<std::array<double, 8>, 3>> c;  // [segment][axis][k]
  bool periodic = false;
  double time_scale = 1.0;                      // the factor applied for the limits
  double snap_cost = 0.0;                       // sum over axes of int snap^2 dt

  double duration() const;
  // Derivative `order` (0-4) at time t from the start (periodic: wraps; else clamps).
  Vec3 eval(double t, int order = 0) const;
  // Largest |velocity| and |acceleration| component, sampled densely.
  double max_speed() const;
  double max_accel() const;
  // For the vehicle: positions relative to the first waypoint, in single precision.
  qr_traj_t to_qr_traj() const;
};

// Waypoints: >= 2 (>= 3 for periodic). Throws std::invalid_argument otherwise, or with
// more than QR_TRAJ_MAX_SEG segments.
MinSnapTrajectory plan_min_snap(const std::vector<Vec3>& waypoints, const MinSnapConfig& cfg);

// The project's standard figure-8 (the lemniscate of figure8() in trajectory.hpp, 2 x 1 m
// around `center`) as a periodic minimum-snap trajectory through n waypoints on it, at
// most 1.6 m/s and 2.5 m/s^2 per axis.
MinSnapTrajectory plan_figure8(const Vec3& center, int n_waypoints = 8);
std::vector<Vec3> figure8_waypoints(const Vec3& center, int n);

// Minimum-snap for one axis with given segment times, exposed for tests.
// Returns the coefficients [segment][k] and the snap cost.
std::vector<std::array<double, 8>> min_snap_axis(const std::vector<double>& w, const std::vector<double>& T,
                                                 bool periodic, double* cost = nullptr);

}  // namespace qsim
