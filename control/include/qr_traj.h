#ifndef QR_TRAJ_H
#define QR_TRAJ_H
/* Piecewise-polynomial position references (minimum-snap trajectories planned on the
 * ground, sim/include/qsim/min_snap.hpp): evaluation of position, velocity and
 * acceleration for the position loop's reference and feed-forward. C11, no heap, single
 * precision; the firmware and the simulator run this same code.
 *
 * Segment i has duration T_i and, per axis, 8 coefficients in normalized time
 * tau = (t - t_i) / T_i in [0, 1]:  p(t) = sum_k c[axis][k] tau^k. Positions are relative
 * to the trajectory's start point (the vehicle's home when it is flown). A periodic
 * trajectory repeats; otherwise the end point is held. */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define QR_TRAJ_MAX_SEG 16
#define QR_TRAJ_COEF 8

typedef struct {
  float duration; /* [s] */
  float c[3][QR_TRAJ_COEF];
} qr_traj_seg_t;

typedef struct {
  qr_traj_seg_t seg[QR_TRAJ_MAX_SEG];
  uint8_t n;     /* segments */
  bool periodic; /* repeat after the last segment */
} qr_traj_t;

float qr_traj_duration(const qr_traj_t *tr);
/* Position [m], velocity [m/s] and acceleration [m/s^2] at time t [s] from the start;
 * any of the outputs may be NULL. False if the trajectory is empty. */
bool qr_traj_eval(const qr_traj_t *tr, float t, float p[3], float v[3], float a[3]);

#ifdef __cplusplus
}
#endif

#endif /* QR_TRAJ_H */
