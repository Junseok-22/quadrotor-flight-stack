#include "qr_pos.h"

#include <math.h>
#include <string.h>

#include "qr_ctrl_gains.h"
#include "qr_math.h"

#define QR_GRAVITY 9.80665f
#define QR_DEG 0.0174532925f

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

void qr_pos_config_default(qr_pos_config_t *cfg) {
  memset(cfg, 0, sizeof(*cfg));
  cfg->dt = 1.0f / 50.0f;
  cfg->mass = QR_DESIGN_MASS;
  cfg->gravity = QR_GRAVITY;
  /* Bandwidth separation below the 10 rad/s attitude loop: velocity ~3-4 rad/s,
     position ~1 rad/s, integrator zero a decade under the velocity crossover. */
  const float kp[3] = {1.0f, 1.0f, 1.2f}, kv[3] = {3.0f, 3.0f, 4.0f}, ki[3] = {1.0f, 1.0f, 2.0f};
  for (int i = 0; i < 3; ++i) {
    cfg->kp_pos[i] = kp[i];
    cfg->kp_vel[i] = kv[i];
    cfg->ki_vel[i] = ki[i];
    cfg->int_limit[i] = 3.0f;
  }
  cfg->vel_max_xy = 6.0f;
  cfg->vel_max_z = 3.0f;
  cfg->tilt_max = 45.0f * QR_DEG;
  cfg->thrust_min = 0.1f * cfg->mass * cfg->gravity;
  /* Keep 10% of the maximum collective thrust in reserve for attitude control. */
  cfg->thrust_max = 0.9f * 4.0f * QR_DESIGN_KF * QR_DESIGN_W_MAX * QR_DESIGN_W_MAX;
}

void qr_pos_init(qr_pos_t *c, const qr_pos_config_t *cfg) {
  memset(c, 0, sizeof(*c));
  c->cfg = *cfg;
}

void qr_pos_update(qr_pos_t *c, const qr_ref_t *ref, const float p[3], const float v[3],
                   float force_sp[3], float q_sp[4]) {
  const qr_pos_config_t *k = &c->cfg;

  float vel_sp[3];
  for (int i = 0; i < 3; ++i) vel_sp[i] = ref->v[i] + k->kp_pos[i] * (ref->p[i] - p[i]);
  const float vxy = sqrtf(vel_sp[0] * vel_sp[0] + vel_sp[1] * vel_sp[1]);
  if (vxy > k->vel_max_xy) {
    vel_sp[0] *= k->vel_max_xy / vxy;
    vel_sp[1] *= k->vel_max_xy / vxy;
  }
  vel_sp[2] = clampf(vel_sp[2], -k->vel_max_z, k->vel_max_z);

  float e[3];
  for (int i = 0; i < 3; ++i) e[i] = vel_sp[i] - v[i];
  if (!c->primed) {
    memcpy(c->e_prev, e, sizeof(e));
    c->primed = true;
  }
  /* Anti-windup: hold the integrator while the force output is being limited. */
  if (!c->saturated) {
    for (int i = 0; i < 3; ++i) {
      c->integ[i] = clampf(c->integ[i] + 0.5f * k->ki_vel[i] * k->dt * (e[i] + c->e_prev[i]),
                           -k->int_limit[i], k->int_limit[i]);
    }
  }
  memcpy(c->e_prev, e, sizeof(e));

  for (int i = 0; i < 3; ++i) {
    force_sp[i] = k->mass * (ref->a[i] + k->kp_vel[i] * e[i] + c->integ[i]);
  }
  force_sp[2] += k->mass * k->gravity;
  c->saturated = qr_force_limit(force_sp, k->tilt_max, k->thrust_min, k->thrust_max);

  float b3[3], R[9];
  const float n = qr_v3_norm(force_sp);
  for (int i = 0; i < 3; ++i) b3[i] = force_sp[i] / n;
  if (qr_rot_from_b3_yaw(b3, ref->yaw, R)) qr_rot_to_quat(R, q_sp);
}
