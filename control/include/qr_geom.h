#ifndef QR_GEOM_H
#define QR_GEOM_H
/* Geometric tracking controller on SE(3) (Lee, Leok, McClamroch, CDC 2010), adapted
 * to ENU / FLU (thrust along +body z, gravity -z). C11, no heap, single precision.
 *
 * Position step (slow rate):
 *   F   = -kx ex - kv ev + ki int(-ev - (kx/kv) ex) + m g e3 + m a_ref (tilt / thrust limited)
 *       = kv (v_d - v) + ki int(v_d - v) + m g e3 + m a_ref,  v_d = v_ref - (kx/kv) ex
 *   v_d is limited to vel_max_xy / vel_max_z (position-error saturation), so a large
 *   position error does not build up an unbounded speed.
 *   R_d = [b1_d, b2_d, b3_d], b3_d = F/|F|, heading from yaw_ref
 * Attitude step (fast rate, every gyro sample):
 *   e_R = 1/2 vee(R_d^T R - R^T R_d),   e_W = W - R^T R_d W_d
 *   M   = -kR e_R - kW e_W + W x J W - J (W^ R^T R_d W_d - R^T R_d W_d_dot)
 *   f   = F . R e3
 * Torque and thrust go through the same mixer as the cascaded controller.
 * v_d - v is the cascaded loop's velocity-setpoint error (v_ref + Kp (p_ref - p) - v).
 * With the default gains and limits the translational law is then identical to the
 * cascaded controller's for any state, saturated or not, so a comparison isolates the
 * attitude layer (see qr_geom_config_default). */
#include <stdbool.h>

#include "qr_ctrl.h"
#include "qr_pos.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  float dt_pos, dt_att;           /* [s] */
  float mass, gravity, inertia[3];
  float kx[3], kv[3];             /* [N/m], [N/(m/s)] */
  float ki[3];                    /* integral of the velocity error [N/m] */
  float int_limit[3];             /* [N] */
  float vel_max_xy, vel_max_z;    /* limits on v_d [m/s] */
  float kR[3], kW[3];             /* [N m/rad], [N m/(rad/s)] */
  float tilt_max, thrust_min, thrust_max;
  float gyro_lpf_hz;
  float arm, kf, km, rotor_speed_max;
  bool omega_ff;                  /* use the reference body-rate feed-forward */
} qr_geom_config_t;

typedef struct {
  qr_geom_config_t cfg;
  qr_lpf1_t gyro_lpf[3];
  qr_mixer_t mixer;
  float integ[3], ei_prev[3];
  bool primed;
  float force_sp[3]; /* desired world force [N] */
  float R_d[9];      /* desired attitude */
  float thrust;      /* latest collective thrust [N] */
  float torque[3];   /* latest torque command [N m] */
  bool force_limited, mixer_saturated;
} qr_geom_t;

void qr_geom_config_default(qr_geom_config_t *cfg);
void qr_geom_init(qr_geom_t *c, const qr_geom_config_t *cfg);
void qr_geom_position_step(qr_geom_t *c, const qr_ref_t *ref, const float p[3], const float v[3]);
void qr_geom_attitude_step(qr_geom_t *c, const qr_ref_t *ref, const float q[4],
                           const float gyro[3], float rotor_cmd[4]);

#ifdef __cplusplus
}
#endif

#endif /* QR_GEOM_H */
