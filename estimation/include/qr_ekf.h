#ifndef QR_EKF_H
#define QR_EKF_H
/* Error-state extended Kalman filter for the quadrotor: IMU-driven propagation of a
 * nominal state, with a 15-element error state carrying the covariance. The derivation
 * is in docs/ekf.md. Plain C11, single precision, fixed sizes, no heap: the same code
 * runs in the simulator and on the STM32F4.
 *
 * Frames and conventions follow docs/conventions.md: world ENU (gravity -z), body FLU,
 * Hamilton quaternions [w, x, y, z] rotating body to world.
 *
 * Nominal state x: position p, velocity v (world), attitude q (body -> world),
 *                  accelerometer bias ba and gyro bias bg (body).
 * Error state dx (15): [dp(3) dv(3) dth(3) dba(3) dbg(3)], with
 *   p_true = p + dp,  v_true = v + dv,  q_true = q ⊗ exp(dth)   (dth in the body frame),
 *   ba_true = ba + dba,  bg_true = bg + dbg.
 * Covariance P (15 x 15, row-major) is the covariance of dx. */
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define QR_EKF_N 15
enum { QR_EKF_P = 0, QR_EKF_V = 3, QR_EKF_TH = 6, QR_EKF_BA = 9, QR_EKF_BG = 12 };

typedef struct {
  float gyro_noise;     /* white gyro noise density [rad/s/sqrt(Hz)] */
  float accel_noise;    /* white accelerometer noise density [m/s^2/sqrt(Hz)] */
  float gyro_bias_rw;   /* gyro bias random walk [rad/s^2/sqrt(Hz)] */
  float accel_bias_rw;  /* accelerometer bias random walk [m/s^3/sqrt(Hz)] */
  float gravity;        /* [m/s^2], acts along -z world */
} qr_ekf_params_t;

typedef struct {
  float p[3], v[3], q[4], ba[3], bg[3];
} qr_ekf_nominal_t;

typedef struct {
  qr_ekf_params_t prm;
  qr_ekf_nominal_t x;
  float P[QR_EKF_N * QR_EKF_N];
  float gyro_prev[3], accel_prev[3]; /* the previous IMU sample (start of the next interval) */
  bool have_prev;
  float scratch[2][QR_EKF_N * QR_EKF_N]; /* Phi and Phi P, kept here rather than on the stack */
} qr_ekf_t;

/* Start at x0 with a diagonal covariance, sigma0[i] the 1-sigma of error-state i. */
void qr_ekf_init(qr_ekf_t *f, const qr_ekf_params_t *prm, const qr_ekf_nominal_t *x0,
                 const float sigma0[QR_EKF_N]);

/* One IMU sample: gyro [rad/s] and specific force [m/s^2] in the body frame, taken dt
 * seconds after the previous one. The first call only stores the sample (the filter's
 * state is taken to be at that sample's time); every later call propagates the state
 * and covariance across the interval, using both samples (trapezoidal). */
void qr_ekf_predict(qr_ekf_t *f, const float gyro[3], const float accel[3], float dt);

/* ---- The two halves of a prediction step, exposed for tests ---- */

/* Propagate the nominal state across one interval, with the IMU samples (g0, a0) at its
 * start and (g1, a1) at its end. */
void qr_ekf_propagate_nominal(qr_ekf_nominal_t *x, const float g0[3], const float a0[3],
                              const float g1[3], const float a1[3], float gravity, float dt);

/* Error-state transition matrix Phi (row-major 15 x 15) of that interval, linearized
 * at x (the nominal state at the start of the interval). */
void qr_ekf_transition(const qr_ekf_nominal_t *x, const float g0[3], const float a0[3],
                       const float g1[3], const float a1[3], float dt, float Phi[QR_EKF_N * QR_EKF_N]);

/* Discrete process noise of one interval (diagonal), added to P after Phi P Phi^T. */
void qr_ekf_process_noise(const qr_ekf_params_t *prm, float dt, float Qd[QR_EKF_N]);

/* Quaternion helpers (Hamilton, [w x y z]). */
void qr_quat_mul(const float a[4], const float b[4], float out[4]);
void qr_quat_exp(const float r[3], float q[4]); /* rotation vector -> unit quaternion */
void qr_quat_normalize(float q[4]);

#ifdef __cplusplus
}
#endif

#endif /* QR_EKF_H */
