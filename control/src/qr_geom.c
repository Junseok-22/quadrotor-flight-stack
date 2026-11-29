#include "qr_geom.h"

#include <math.h>
#include <string.h>

#include "qr_ctrl_gains.h"
#include "qr_math.h"

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

void qr_geom_config_default(qr_geom_config_t *cfg) {
  static const float kr[3] = QR_GEOM_KR, kw[3] = QR_GEOM_KW;
  qr_pos_config_t pc;
  qr_pos_config_default(&pc);
  memset(cfg, 0, sizeof(*cfg));
  cfg->dt_pos = pc.dt;
  cfg->dt_att = 1.0f / (float)QR_RATE_LOOP_HZ;
  cfg->mass = pc.mass;
  cfg->gravity = pc.gravity;
  cfg->inertia[0] = QR_DESIGN_JXX;
  cfg->inertia[1] = QR_DESIGN_JYY;
  cfg->inertia[2] = QR_DESIGN_JZZ;
  /* Cascaded law: a = a_ref + Kv (v_sp - v) + Ki int(v_sp - v), v_sp = v_ref + Kp e.
     Matching it term by term: kx = m Kv Kp, kv = m Kv, ki = m Ki, same v_sp limits. */
  cfg->vel_max_xy = pc.vel_max_xy;
  cfg->vel_max_z = pc.vel_max_z;
  for (int i = 0; i < 3; ++i) {
    cfg->kx[i] = pc.mass * pc.kp_vel[i] * pc.kp_pos[i];
    cfg->kv[i] = pc.mass * pc.kp_vel[i];
    cfg->ki[i] = pc.mass * pc.ki_vel[i];
    cfg->int_limit[i] = pc.mass * pc.int_limit[i];
    cfg->kR[i] = kr[i];
    cfg->kW[i] = kw[i];
  }
  cfg->tilt_max = pc.tilt_max;
  cfg->thrust_min = pc.thrust_min;
  cfg->thrust_max = pc.thrust_max;
  cfg->gyro_lpf_hz = QR_GYRO_LPF_HZ;
  cfg->arm = QR_DESIGN_ARM;
  cfg->kf = QR_DESIGN_KF;
  cfg->km = QR_DESIGN_KM;
  cfg->rotor_speed_max = QR_DESIGN_W_MAX;
  cfg->omega_ff = true;
}

void qr_geom_init(qr_geom_t *c, const qr_geom_config_t *cfg) {
  memset(c, 0, sizeof(*c));
  c->cfg = *cfg;
  for (int i = 0; i < 3; ++i) qr_lpf1_init(&c->gyro_lpf[i], cfg->gyro_lpf_hz, cfg->dt_att);
  qr_mixer_init(&c->mixer, cfg->arm, cfg->kf, cfg->km, cfg->rotor_speed_max);
  c->R_d[0] = c->R_d[4] = c->R_d[8] = 1.0f;
  c->force_sp[2] = cfg->mass * cfg->gravity;
}

void qr_geom_position_step(qr_geom_t *c, const qr_ref_t *ref, const float p[3], const float v[3]) {
  const qr_geom_config_t *k = &c->cfg;
  /* -kx ex - kv ev = kv (v_d - v) with v_d = v_ref - (kx / kv) ex; limiting v_d is the
     position-error saturation that keeps large waypoint hops at a sane speed. */
  float v_d[3], ei[3];
  for (int i = 0; i < 3; ++i) v_d[i] = ref->v[i] - k->kx[i] / k->kv[i] * (p[i] - ref->p[i]);
  qr_vel_limit(v_d, k->vel_max_xy, k->vel_max_z);
  for (int i = 0; i < 3; ++i) ei[i] = v_d[i] - v[i];
  if (!c->primed) {
    memcpy(c->ei_prev, ei, sizeof(ei));
    c->primed = true;
  }
  if (!c->force_limited) { /* anti-windup: hold while the force is limited */
    for (int i = 0; i < 3; ++i) {
      c->integ[i] = clampf(c->integ[i] + 0.5f * k->ki[i] * k->dt_pos * (ei[i] + c->ei_prev[i]),
                           -k->int_limit[i], k->int_limit[i]);
    }
  }
  memcpy(c->ei_prev, ei, sizeof(ei));

  for (int i = 0; i < 3; ++i) {
    c->force_sp[i] = k->kv[i] * ei[i] + c->integ[i] + k->mass * ref->a[i];
  }
  c->force_sp[2] += k->mass * k->gravity;
  c->force_limited = qr_force_limit(c->force_sp, k->tilt_max, k->thrust_min, k->thrust_max);

  float b3[3];
  const float n = qr_v3_norm(c->force_sp);
  for (int i = 0; i < 3; ++i) b3[i] = c->force_sp[i] / n;
  qr_rot_from_b3_yaw(b3, ref->yaw, c->R_d);
}

void qr_geom_attitude_step(qr_geom_t *c, const qr_ref_t *ref, const float q[4],
                           const float gyro[3], float rotor_cmd[4]) {
  const qr_geom_config_t *k = &c->cfg;
  float R[9];
  qr_quat_to_rot(q, R);

  /* RtRd = R^T R_d; e_R = 1/2 vee(R_d^T R - R^T R_d) = 1/2 vee(RtRd^T - RtRd). */
  float RtRd[9];
  for (int r = 0; r < 3; ++r) {
    for (int col = 0; col < 3; ++col) {
      RtRd[3 * r + col] = R[r] * c->R_d[col] + R[3 + r] * c->R_d[3 + col] + R[6 + r] * c->R_d[6 + col];
    }
  }
  const float eR[3] = {0.5f * (RtRd[5] - RtRd[7]), 0.5f * (RtRd[6] - RtRd[2]),
                       0.5f * (RtRd[1] - RtRd[3])};

  float W[3];
  for (int i = 0; i < 3; ++i) W[i] = qr_lpf1_update(&c->gyro_lpf[i], gyro[i]);

  /* Desired rate and acceleration expressed in the current body frame. */
  float Wd[3] = {0.0f, 0.0f, 0.0f}, Wd_dot[3] = {0.0f, 0.0f, 0.0f};
  if (k->omega_ff) {
    for (int r = 0; r < 3; ++r) {
      Wd[r] = RtRd[3 * r] * ref->omega[0] + RtRd[3 * r + 1] * ref->omega[1] +
              RtRd[3 * r + 2] * ref->omega[2];
      Wd_dot[r] = RtRd[3 * r] * ref->omega_dot[0] + RtRd[3 * r + 1] * ref->omega_dot[1] +
                  RtRd[3 * r + 2] * ref->omega_dot[2];
    }
  }

  float JW[3], gyro_term[3], WxWd[3];
  for (int i = 0; i < 3; ++i) JW[i] = k->inertia[i] * W[i];
  qr_v3_cross(W, JW, gyro_term);
  qr_v3_cross(W, Wd, WxWd);
  for (int i = 0; i < 3; ++i) {
    const float eW = W[i] - Wd[i];
    c->torque[i] = -k->kR[i] * eR[i] - k->kW[i] * eW + gyro_term[i] -
                   k->inertia[i] * (WxWd[i] - Wd_dot[i]);
  }

  c->thrust = clampf(qr_thrust_along_body_z(c->force_sp, q), k->thrust_min, k->thrust_max);
  c->mixer_saturated = qr_mixer_update(&c->mixer, c->thrust, c->torque, rotor_cmd);
}
