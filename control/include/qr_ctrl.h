#ifndef QR_CTRL_H
#define QR_CTRL_H
/*
 * Attitude and rate control for the quadrotor.
 * C11, no heap, single precision, fixed step. Runs unchanged in the sim and on the MCU.
 *
 * Conventions (docs/conventions.md): body frame FLU; quaternions Hamilton [w, x, y, z],
 * body -> world. Rotor order 0 FL (CW), 1 FR (CCW), 2 RR (CW), 3 RL (CCW).
 *
 * Usage:
 *   qr_ctrl_config_t cfg;  qr_ctrl_config_default(&cfg);   // gains from qr_ctrl_gains.h
 *   qr_ctrl_t ctrl;        qr_ctrl_init(&ctrl, &cfg);
 *   attitude tick (250 Hz): qr_ctrl_attitude_step(&ctrl, q, q_sp);
 *   rate tick (1 kHz):      qr_ctrl_rate_step(&ctrl, gyro, thrust, rotor_cmd);
 *
 * Discretization matches the MATLAB design check (matlab/design_attitude.m):
 * Tustin for the gyro low-pass, the integrator and the filtered derivative.
 */
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- First-order low-pass: Tustin discretization of 1 / (tau s + 1) ---- */
typedef struct {
  float k;       /* 2 tau / dt; negative = pass-through */
  float x_prev;
  float y_prev;
  bool primed;
} qr_lpf1_t;

void qr_lpf1_init(qr_lpf1_t *f, float cutoff_hz, float dt);
float qr_lpf1_update(qr_lpf1_t *f, float x);

/* ---- PID ----
 * u = Kp e + Ki int(e) - Kd s/(Tf s + 1) y        e = setpoint - y
 * D acts on the measurement (no kick on setpoint steps). The integrator is
 * trapezoidal, clamped to +-i_limit, and held whenever integrating would push a
 * saturated output further into saturation (conditional-integration anti-windup). */
typedef struct {
  float kp, ki, kd, tf, dt;
  float out_limit, i_limit;
  float integ;
  float e_prev, y_prev, d;
  bool primed;
} qr_pid_t;

void qr_pid_init(qr_pid_t *p, float kp, float ki, float kd, float tf, float dt,
                 float out_limit, float i_limit);
void qr_pid_reset(qr_pid_t *p);
float qr_pid_update(qr_pid_t *p, float setpoint, float measurement);

/* ---- X-quad mixer ----
 * [thrust N, torque N m] -> rotor speed commands [rad/s]. Priorities when a rotor
 * would leave [0, f_max]: roll/pitch torque > collective thrust > yaw torque.
 *   1. roll/pitch differential scaled down only if it alone spans more than f_max
 *   2. collective shifted just enough to fit it (e.g. raised near zero thrust, so a
 *      fast descent keeps attitude authority)
 *   3. yaw scaled into the remaining headroom (it has the least authority)
 * Returns true if any of these changed the request. */
typedef struct {
  float a;           /* arm projection on body x/y: arm / sqrt(2) [m] */
  float km_over_kf;  /* [m] */
  float kf;          /* [N/(rad/s)^2] */
  float f_max;       /* per-rotor thrust limit [N] */
} qr_mixer_t;

void qr_mixer_init(qr_mixer_t *m, float arm, float kf, float km, float rotor_speed_max);
bool qr_mixer_update(const qr_mixer_t *m, float thrust, const float torque[3],
                     float rotor_cmd[4]);

/* ---- Attitude P: body-rate setpoint from quaternion error ----
 * Tilt has priority over heading (as in PX4): the desired attitude is replaced by
 *   q_d = q_red * Rz(w psi),  w = kp_yaw / kp_roll (<= 1),
 * where q_red turns the current thrust axis onto the desired one by the shortest
 * rotation and psi is the heading error left after it. Then
 *   q_e = conj(q) * q_d,  rate_sp = k .* 2 sign(q_e.w) q_e.xyz  (clamped per axis)
 * with k = (kp_roll, kp_pitch, kp_yaw / w), so for small errors this is the plain
 * per-axis P with gains kp and 2 q_e.xyz the body-frame rotation vector. Without the
 * reduction a large heading change bends the thrust axis off its shortest path once
 * the (much lower) yaw rate limit clamps. */
void qr_att_rate_setpoint(const float kp[3], const float rate_limit[3], const float q[4],
                          const float q_sp[4], float rate_sp[3]);

/* ---- Complete controller ---- */
typedef struct {
  float dt_rate;            /* rate-loop period [s] */
  float inertia[3];         /* [kg m^2] */
  float rate_kp[3], rate_ki[3], rate_kd[3], rate_tf[3];
  float rate_out_limit[3];  /* angular-acceleration command limit [rad/s^2] */
  float rate_i_limit[3];    /* integrator limit [rad/s^2] */
  float gyro_lpf_hz;
  float att_kp[3];          /* [1/s] */
  float rate_limit[3];      /* body-rate setpoint limit [rad/s] */
  float arm, kf, km, rotor_speed_max;
} qr_ctrl_config_t;

typedef struct {
  qr_ctrl_config_t cfg;
  qr_lpf1_t gyro_lpf[3];
  qr_pid_t pid[3];
  qr_mixer_t mixer;
  float rate_sp[3];     /* active body-rate setpoint [rad/s] */
  float torque_cmd[3];  /* latest rate-loop output [N m] */
  bool saturated;       /* mixer saturated on the latest rate step */
} qr_ctrl_t;

/* Gains and model from qr_ctrl_gains.h; limits from the available torque at hover. */
void qr_ctrl_config_default(qr_ctrl_config_t *cfg);
void qr_ctrl_init(qr_ctrl_t *c, const qr_ctrl_config_t *cfg);
void qr_ctrl_attitude_step(qr_ctrl_t *c, const float q[4], const float q_sp[4]);
void qr_ctrl_set_rate_setpoint(qr_ctrl_t *c, const float rate_sp[3]);
void qr_ctrl_rate_step(qr_ctrl_t *c, const float gyro[3], float thrust, float rotor_cmd[4]);

#ifdef __cplusplus
}
#endif

#endif /* QR_CTRL_H */
