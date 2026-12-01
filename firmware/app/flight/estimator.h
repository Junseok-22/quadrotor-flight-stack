#ifndef ESTIMATOR_H
#define ESTIMATOR_H
/* The error-state EKF (estimation/qr_ekf) on the flight controller. It runs in the rate
 * task after each motor command, so control latency doesn't change: IMU propagation on
 * every sample, then the updates whose data arrived (barometer from the LPS25HB, GPS fix
 * and magnetometer from the simulator bridge: this board has no part for them).
 *
 * It starts on the first sample with a GPS fix and a magnetometer reading: attitude
 * aligned from the accelerometer and the field, position and velocity from the fix.
 * Home is the estimate at arming (the first non-preflight frame); the position loop
 * flies relative to it, as the simulator's twin does. */
#include <stdbool.h>
#include <stdint.h>

#include "bridge_proto.h"

typedef struct {
  float p[3], v[3], q[4], bg[3], ba[3];
  float pos_sigma[3], att_sigma[3]; /* 1-sigma per axis [m], per body axis [rad] */
  float home[3];
  uint64_t arm_time_us; /* simulation time of arming: a trajectory's t = 0 */
  bool armed; /* home set */
} est_out_t;

typedef struct {
  uint32_t predicts;
  uint32_t gps_fused, gps_rejected, mag_fused, mag_rejected, baro_fused, baro_rejected;
  uint32_t cycles_max;         /* one estimator step, longest [CPU cycles] */
  float pos_err_max, att_err_max_deg; /* vs the bridge's truth, after arming */
  float pos_sigma, att_sigma_deg;     /* the filter's current 1-sigma (3D) */
} est_stats_t;

void est_init(void);
/* One IMU sample (body frame, rad/s and m/s^2), dt after the previous one; `frame` is the
 * SENSOR frame it came with (GPS, magnetometer, truth; may be NULL off the bridge). */
void est_step(const float gyro[3], const float accel[3], float dt, const bridge_sensor_t *frame);
/* A new barometric altitude above the ISA reference (world z). */
void est_baro(float altitude_m);
/* Latest estimate; false until the filter has started. Safe from any task. */
bool est_get(est_out_t *out);
void est_get_stats(est_stats_t *out);
/* For telemetry: the longest estimator step [cycles] and the measurement components
 * rejected, since the last call. */
void est_take_window(uint32_t *step_cycles_max, uint32_t *rejected);

/* CPU cycles per call, averaged; run once at boot, before the filter starts. */
typedef struct {
  uint32_t predict, gps, mag, baro;
} est_bench_t;
void est_benchmark(est_bench_t *out);

#endif /* ESTIMATOR_H */
