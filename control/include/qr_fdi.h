#ifndef QR_FDI_H
#define QR_FDI_H
/* Rotor failure detection and isolation from the rate gyro and the rotor commands.
 * C11, no heap, single precision.
 *
 * The detector runs the vehicle's rotational model on what it commands: a first-order
 * motor lag from command to rotor speed, thrust k_f w^2 and drag torque k_m w^2 through
 * the rotor geometry, rotational damping, and Euler's equation. Over a sliding window it
 * compares the change in body rate the gyro measured with the change the model predicts.
 * The difference, as an average torque, is what the rotors failed to deliver. (A gyro bias
 * cancels in the difference.)
 *
 * A thrust shortfall df on rotor i leaves the torque residual -df [y_i, -x_i, -s_i k_m/k_f]:
 * each rotor's signature points a different way (its roll, pitch and yaw signs). The
 * residual is matched against the four; a rotor is declared failed when one explains it
 * (cosine >= min_cos) with a shortfall above threshold_n, for `persist` samples running. */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define QR_FDI_MAX_WINDOW 64

typedef struct {
  float dt;                  /* sample period [s] */
  float inertia[3];          /* diagonal [kg m^2] */
  float k_thrust, k_moment;  /* f = k_thrust w^2, drag torque = k_moment w^2 */
  float motor_tau;           /* [s] */
  float rotor_speed_max;     /* commands clip here [rad/s] */
  float rotor_pos[4][2];     /* x, y of each rotor, body FLU [m] */
  float spin[4];             /* +1 counter-clockwise */
  float drag_rot;            /* rotational damping [N m/(rad/s)] */
  int window;                /* samples (<= QR_FDI_MAX_WINDOW) */
  float threshold_n;         /* thrust shortfall to declare [N] */
  float min_cos;             /* how well one rotor must explain the residual */
  int persist;               /* consecutive samples */
} qr_fdi_config_t;

typedef struct {
  qr_fdi_config_t cfg;
  float rotor_speed[4];      /* the model's rotor speeds [rad/s] */
  float omega_hist[QR_FDI_MAX_WINDOW + 1][3];
  float pred_hist[QR_FDI_MAX_WINDOW][3]; /* predicted d(omega) per sample */
  float pred_sum[3];
  uint32_t n;                /* samples seen */
  int streak, candidate;
  int failed;                /* -1: none; else the rotor, latched */
  float residual_torque[3];  /* latest [N m] */
  float shortfall[4];        /* latest estimate per rotor [N] */
} qr_fdi_t;

/* Defaults for this vehicle (docs/conventions.md): 30 ms window, 0.5 N (20% of the hover
 * thrust per rotor), cosine 0.95, 10 samples. */
void qr_fdi_config_default(qr_fdi_config_t *c);
void qr_fdi_init(qr_fdi_t *f, const qr_fdi_config_t *c, float hover_rotor_speed);
/* One sample: body rate [rad/s] and the rotor speed commands sent this sample [rad/s].
 * Returns the failed rotor (0-3, latched once declared) or -1. */
int qr_fdi_step(qr_fdi_t *f, const float gyro[3], const float rotor_cmd[4]);

#ifdef __cplusplus
}
#endif

#endif /* QR_FDI_H */
