#ifndef QR_POS_H
#define QR_POS_H
/* Cascaded position controller (outer loops of the cascaded flight controller).
 * C11, no heap, single precision, fixed step.
 *
 *   vel_sp = v_ref + Kp (p_ref - p)                       (limited)
 *   acc_sp = a_ref + Kv (vel_sp - v) + Ki int(vel_sp - v) (anti-windup)
 *   F      = m (acc_sp + g e3)                             (tilt / thrust limited)
 *   q_sp   = attitude with body z along F and heading yaw_ref
 *
 * The rate/attitude loops (qr_ctrl.h) then track q_sp; the collective thrust is F
 * projected on the current body z axis (qr_thrust_along_body_z). World frame ENU. */
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Trajectory reference shared by the position controllers. */
typedef struct {
  float p[3], v[3], a[3]; /* world [m], [m/s], [m/s^2] */
  float yaw;              /* heading [rad] */
  float omega[3];         /* desired body rate, desired body frame [rad/s] (geometric FF) */
  float omega_dot[3];     /* its derivative [rad/s^2] */
} qr_ref_t;

typedef struct {
  float dt;                      /* loop period [s] */
  float mass, gravity;
  float kp_pos[3];               /* [1/s] */
  float kp_vel[3], ki_vel[3];    /* [1/s], [1/s^2] */
  float int_limit[3];            /* [m/s^2] */
  float vel_max_xy, vel_max_z;   /* velocity setpoint limits [m/s] */
  float tilt_max;                /* [rad] */
  float thrust_min, thrust_max;  /* collective thrust [N] */
} qr_pos_config_t;

typedef struct {
  qr_pos_config_t cfg;
  float integ[3];
  float e_prev[3];
  bool primed;
  bool saturated; /* force was limited on the latest step */
} qr_pos_t;

void qr_pos_config_default(qr_pos_config_t *cfg);
void qr_pos_init(qr_pos_t *c, const qr_pos_config_t *cfg);
/* p, v: world position/velocity estimate. Outputs the desired world force [N] and
 * the attitude setpoint for the attitude loop. */
void qr_pos_update(qr_pos_t *c, const qr_ref_t *ref, const float p[3], const float v[3],
                   float force_sp[3], float q_sp[4]);

#ifdef __cplusplus
}
#endif

#endif /* QR_POS_H */
