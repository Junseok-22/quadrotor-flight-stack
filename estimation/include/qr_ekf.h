#ifndef QR_EKF_H
#define QR_EKF_H
/* Error-state extended Kalman filter for the quadrotor: IMU-driven propagation of a
 * nominal state, with a 19-element error state carrying the covariance, corrected by
 * GPS, barometer and magnetometer. The derivation is in docs/ekf.md. Plain C11, single
 * precision, fixed sizes, no heap: the same code runs in the simulator and on the STM32F4.
 *
 * Frames and conventions follow docs/conventions.md: world ENU (gravity -z), body FLU,
 * Hamilton quaternions [w, x, y, z] rotating body to world.
 *
 * Nominal state x: position p, velocity v (world), attitude q (body -> world),
 *   accelerometer bias ba and gyro bias bg (body), GPS position error dg (world, a slow
 *   Gauss-Markov drift) and barometer altitude error db (Gauss-Markov drift).
 * Error state dx (19): [dp(3) dv(3) dth(3) dba(3) dbg(3) ddg(3) ddb(1)], with
 *   p_true = p + dp, v_true = v + dv, q_true = q ⊗ exp(dth)  (dth in the body frame),
 *   and plain addition for the biases and drifts.
 * Covariance P (19 x 19, row-major) is the covariance of dx. */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define QR_EKF_N 19
enum { QR_EKF_P = 0, QR_EKF_V = 3, QR_EKF_TH = 6, QR_EKF_BA = 9, QR_EKF_BG = 12, QR_EKF_DG = 15, QR_EKF_DB = 18 };
#define QR_EKF_GPS_RESET_FIXES 5 /* fixes in a row with a position component gated out */
#define QR_EKF_HIST 256 /* nominal-state history for delayed measurements: 256 IMU samples */

typedef struct {
  float gyro_noise;      /* white gyro noise density [rad/s/sqrt(Hz)] */
  float accel_noise;     /* white accelerometer noise density [m/s^2/sqrt(Hz)] */
  float gyro_bias_rw;    /* gyro bias random walk [rad/s^2/sqrt(Hz)] */
  float accel_bias_rw;   /* accelerometer bias random walk [m/s^3/sqrt(Hz)] */
  float gravity;         /* [m/s^2], acts along -z world */
  float gps_drift_sigma[3]; /* GPS position Gauss-Markov drift, stationary 1-sigma [m] (0: not modelled) */
  float gps_drift_tau;      /* [s] */
  float baro_drift_sigma;   /* barometer altitude Gauss-Markov drift [m] (0: not modelled) */
  float baro_drift_tau;     /* [s] */
  float mag_field[3];       /* Earth field, world ENU [uT] */
  float gate_sigma;         /* reject a measurement component whose innovation exceeds this many
                               sigma of its predicted spread (0: no gate) */
} qr_ekf_params_t;

typedef struct {
  float p[3], v[3], q[4], ba[3], bg[3];
  float dg[3]; /* GPS position drift estimate [m] */
  float db;    /* barometer drift estimate [m] */
} qr_ekf_nominal_t;

typedef struct {
  uint32_t fused, rejected;
} qr_ekf_counts_t;

typedef struct {
  qr_ekf_params_t prm;
  qr_ekf_nominal_t x;
  float P[QR_EKF_N * QR_EKF_N];
  float t; /* time of the latest IMU sample, from the sum of dt [s] */
  float gyro_prev[3], accel_prev[3]; /* the previous IMU sample (start of the next interval) */
  bool have_prev;
  /* Ring of past nominal positions and velocities, one per IMU sample, corrected along
   * with the state at every update: where the filter now thinks the vehicle was. */
  float hist_t[QR_EKF_HIST], hist_p[QR_EKF_HIST][3], hist_v[QR_EKF_HIST][3];
  uint32_t hist_n;
  /* The history is stored net of the corrections injected so far (corr_p, corr_v):
     an entry plus today's sums is the corrected past state, without touching the ring
     at every update. */
  float corr_p[3], corr_v[3];
  /* Phi's structural non-zeros per row (fixed by the error-state layout), and the
     per-dt constants (Gauss-Markov decays, process noise), recomputed when dt changes. */
  uint8_t nzc[QR_EKF_N][QR_EKF_N], nzn[QR_EKF_N];
  float cached_dt, decay[4], Qd[QR_EKF_N];
  qr_ekf_counts_t gps, baro, mag;
  /* GPS lock-out recovery: fixes in a row with a position component the gate rejected, and
     the resets that ended such runs (QR_EKF_GPS_RESET_FIXES). */
  uint32_t gps_reject_streak, gps_resets;
  float dx[QR_EKF_N];                            /* error-state estimate during an update */
  float scratch[2][QR_EKF_N * QR_EKF_N];         /* Phi and Phi P, kept here rather than on the stack */
} qr_ekf_t;

/* Start at x0 with a diagonal covariance, sigma0[i] the 1-sigma of error-state i. */
void qr_ekf_init(qr_ekf_t *f, const qr_ekf_params_t *prm, const qr_ekf_nominal_t *x0,
                 const float sigma0[QR_EKF_N]);

/* One IMU sample: gyro [rad/s] and specific force [m/s^2] in the body frame, taken dt
 * seconds after the previous one. The first call only stores the sample (the filter's
 * state is taken to be at that sample's time); every later call propagates the state
 * and covariance across the interval, using both samples (trapezoidal). */
void qr_ekf_predict(qr_ekf_t *f, const float gyro[3], const float accel[3], float dt);

/* ---- Measurement updates. Each returns the number of components rejected by the gate. ---- */

/* GPS position and velocity (world ENU), measured `age` seconds before the latest IMU
 * sample (the receiver's latency). Position is p + dg + white noise; velocity v + white
 * noise. Sigmas are the white parts, 1-sigma per axis.
 * Lock-out recovery: when the gate rejects a position component of each of
 * QR_EKF_GPS_RESET_FIXES fixes in a row (a confident filter that is wrong, or a receiver
 * that jumped), the filter believes the GPS again: position and velocity are reset to the
 * fix, with the fix's uncertainty and no correlations. Counted in gps_resets. */
int qr_ekf_update_gps(qr_ekf_t *f, const float pos[3], const float vel[3], float age,
                      const float pos_sigma[3], const float vel_sigma[3]);

/* Barometric altitude above the reference (world z = 0): p_z + db + white noise. */
int qr_ekf_update_baro(qr_ekf_t *f, float altitude, float sigma);

/* Magnetometer, body frame [uT]: R^T mag_field + white noise (hard iron removed). */
int qr_ekf_update_mag(qr_ekf_t *f, const float mag[3], float sigma);

/* Initial attitude from one accelerometer and one magnetometer sample, the vehicle at rest
 * or unaccelerated: tilt from gravity, heading from the levelled field against mag_field
 * (world ENU). */
void qr_ekf_align(const float accel[3], const float mag[3], const float mag_field[3], float q[4]);

/* ---- The pieces, exposed for tests ---- */

void qr_ekf_propagate_nominal(qr_ekf_nominal_t *x, const float g0[3], const float a0[3],
                              const float g1[3], const float a1[3], float gravity, float dt);
void qr_ekf_transition(const qr_ekf_params_t *prm, const qr_ekf_nominal_t *x, const float g0[3],
                       const float a0[3], const float g1[3], const float a1[3], float dt,
                       float Phi[QR_EKF_N * QR_EKF_N]);
void qr_ekf_process_noise(const qr_ekf_params_t *prm, float dt, float Qd[QR_EKF_N]);

/* Quaternion helpers (Hamilton, [w x y z]). */
void qr_quat_mul(const float a[4], const float b[4], float out[4]);
void qr_quat_exp(const float r[3], float q[4]); /* rotation vector -> unit quaternion */
void qr_quat_normalize(float q[4]);

#ifdef __cplusplus
}
#endif

#endif /* QR_EKF_H */
