#include "qr_ctrl.h"

#include <math.h>
#include <string.h>

#include "qr_ctrl_gains.h"

#define QR_PI 3.14159265358979f
#define QR_GRAVITY 9.80665f

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

/* ---------------- low-pass ---------------- */
void qr_lpf1_init(qr_lpf1_t *f, float cutoff_hz, float dt) {
  f->k = cutoff_hz > 0.0f ? 2.0f / (2.0f * QR_PI * cutoff_hz) / dt : -1.0f;
  f->x_prev = f->y_prev = 0.0f;
  f->primed = false;
}

float qr_lpf1_update(qr_lpf1_t *f, float x) {
  if (f->k < 0.0f) return x;
  if (!f->primed) { /* start at the first input: no start-up transient */
    f->x_prev = f->y_prev = x;
    f->primed = true;
  }
  const float y = (x + f->x_prev + (f->k - 1.0f) * f->y_prev) / (f->k + 1.0f);
  f->x_prev = x;
  f->y_prev = y;
  return y;
}

/* ---------------- PID ---------------- */
void qr_pid_init(qr_pid_t *p, float kp, float ki, float kd, float tf, float dt, float out_limit,
                 float i_limit) {
  p->kp = kp;
  p->ki = ki;
  p->kd = kd;
  p->tf = tf;
  p->dt = dt;
  p->out_limit = out_limit;
  p->i_limit = i_limit;
  qr_pid_reset(p);
}

void qr_pid_reset(qr_pid_t *p) {
  p->integ = p->e_prev = p->y_prev = p->d = 0.0f;
  p->primed = false;
}

float qr_pid_update(qr_pid_t *p, float setpoint, float y) {
  const float e = setpoint - y;
  if (!p->primed) {
    p->e_prev = e;
    p->y_prev = y;
    p->d = 0.0f;
    p->primed = true;
  }

  /* Filtered derivative of -y: Tustin of kd s / (tf s + 1). */
  if (p->kd > 0.0f) {
    if (p->tf > 0.0f) {
      p->d = ((2.0f * p->tf - p->dt) * p->d - 2.0f * p->kd * (y - p->y_prev)) /
             (2.0f * p->tf + p->dt);
    } else {
      p->d = -p->kd * (y - p->y_prev) / p->dt;
    }
  }

  const float pterm = p->kp * e;
  const float i_new =
      clampf(p->integ + 0.5f * p->ki * p->dt * (e + p->e_prev), -p->i_limit, p->i_limit);
  const float u_new = pterm + i_new + p->d;
  const bool winding_up = (u_new > p->out_limit && i_new > p->integ) ||
                          (u_new < -p->out_limit && i_new < p->integ);
  if (!winding_up) p->integ = i_new;

  p->e_prev = e;
  p->y_prev = y;
  return clampf(pterm + p->integ + p->d, -p->out_limit, p->out_limit);
}

/* ---------------- mixer ---------------- */
static const float kSx[4] = {1.0f, 1.0f, -1.0f, -1.0f};    /* FL, FR, RR, RL */
static const float kSy[4] = {1.0f, -1.0f, -1.0f, 1.0f};
static const float kSpin[4] = {-1.0f, 1.0f, -1.0f, 1.0f};  /* +1 = CCW */

void qr_mixer_init(qr_mixer_t *m, float arm, float kf, float km, float rotor_speed_max) {
  m->a = arm / sqrtf(2.0f);
  m->km_over_kf = km / kf;
  m->kf = kf;
  m->f_max = kf * rotor_speed_max * rotor_speed_max;
}

bool qr_mixer_update(const qr_mixer_t *m, float thrust, const float torque[3],
                     float rotor_cmd[4]) {
  /* The allocation matrix has orthogonal rows, so its inverse is A^T / row-norms^2:
     f_i = T/4 + sy_i tx/(4a) - sx_i ty/(4a) - spin_i tz/(4 km/kf). */
  float d_rp[4], f_y[4];
  float lo = 0.0f, hi = 0.0f;
  for (int i = 0; i < 4; ++i) {
    d_rp[i] = (kSy[i] * torque[0] - kSx[i] * torque[1]) / (4.0f * m->a);
    f_y[i] = -kSpin[i] * torque[2] / (4.0f * m->km_over_kf);
    lo = fminf(lo, d_rp[i]);
    hi = fmaxf(hi, d_rp[i]);
  }
  bool saturated = false;

  /* 1. Roll/pitch first: if the differential alone spans more than [0, f_max], scale it. */
  float rp_scale = 1.0f;
  if (hi - lo > m->f_max) {
    rp_scale = m->f_max / (hi - lo);
    lo *= rp_scale;
    hi *= rp_scale;
    saturated = true;
  }
  /* 2. Collective next: keep T/4 unless that pushes a rotor out of range, then shift
        it just enough (attitude authority beats thrust, e.g. during a fast descent). */
  float f0 = 0.25f * thrust;
  if (f0 + lo < 0.0f) {
    f0 = -lo;
    saturated = true;
  } else if (f0 + hi > m->f_max) {
    f0 = m->f_max - hi;
    saturated = true;
  }
  float f_rp[4];
  for (int i = 0; i < 4; ++i) f_rp[i] = f0 + rp_scale * d_rp[i];

  /* 3. Yaw last, with whatever headroom is left (it has the least authority). */
  float s = 1.0f;
  for (int i = 0; i < 4; ++i) {
    if (f_y[i] > 0.0f && f_rp[i] + f_y[i] > m->f_max) {
      s = fminf(s, fmaxf(0.0f, (m->f_max - f_rp[i]) / f_y[i]));
    } else if (f_y[i] < 0.0f && f_rp[i] + f_y[i] < 0.0f) {
      s = fminf(s, fmaxf(0.0f, -f_rp[i] / f_y[i]));
    }
  }
  if (s < 1.0f) saturated = true;

  for (int i = 0; i < 4; ++i) {
    const float f = clampf(f_rp[i] + s * f_y[i], 0.0f, m->f_max); /* rounding only */
    rotor_cmd[i] = sqrtf(f / m->kf);
  }
  return saturated;
}

/* ---------------- attitude ---------------- */
/* Hamilton product out = a * b. */
static void quat_mul(const float a[4], const float b[4], float out[4]) {
  out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
  out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
  out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
  out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

static void quat_body_z(const float q[4], float z[3]) {
  z[0] = 2.0f * (q[1] * q[3] + q[0] * q[2]);
  z[1] = 2.0f * (q[2] * q[3] - q[0] * q[1]);
  z[2] = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]);
}

void qr_att_rate_setpoint(const float kp[3], const float rate_limit[3], const float q[4],
                          const float q_sp[4], float rate_sp[3]) {
  /* Reduced attitude: q_red has the desired thrust direction, reached from q by the
     shortest rotation, and q's heading. */
  float z[3], z_sp[3], q_red[4];
  quat_body_z(q, z);
  quat_body_z(q_sp, z_sp);
  const float c = z[0] * z_sp[0] + z[1] * z_sp[1] + z[2] * z_sp[2];
  float qd[4] = {q_sp[0], q_sp[1], q_sp[2], q_sp[3]};
  const float yaw_w = clampf(kp[2] / kp[0], 0.0f, 1.0f);
  if (c > -0.9999f && yaw_w < 1.0f) {
    float tilt[4] = {1.0f + c, z[1] * z_sp[2] - z[2] * z_sp[1], z[2] * z_sp[0] - z[0] * z_sp[2],
                     z[0] * z_sp[1] - z[1] * z_sp[0]};
    const float n = sqrtf(tilt[0] * tilt[0] + tilt[1] * tilt[1] + tilt[2] * tilt[2] +
                          tilt[3] * tilt[3]);
    for (int i = 0; i < 4; ++i) tilt[i] /= n;
    quat_mul(tilt, q, q_red);
    /* q_mix = conj(q_red) * q_sp is a pure rotation about body z (the heading error).
       Keep only the fraction yaw_w of it, so tilt is corrected first. */
    const float q_red_inv[4] = {q_red[0], -q_red[1], -q_red[2], -q_red[3]};
    float q_mix[4];
    quat_mul(q_red_inv, q_sp, q_mix);
    if (q_mix[0] < 0.0f) {
      for (int i = 0; i < 4; ++i) q_mix[i] = -q_mix[i];
    }
    const float half = atan2f(q_mix[3], q_mix[0]);
    const float q_yaw[4] = {cosf(yaw_w * half), 0.0f, 0.0f, sinf(yaw_w * half)};
    quat_mul(q_red, q_yaw, qd);
  }
  /* (if the thrust has to flip completely, the full error already contains no yaw) */

  /* q_e = conj(q) * qd: rotation from current to desired, body frame. */
  const float q_inv[4] = {q[0], -q[1], -q[2], -q[3]};
  float qe[4];
  quat_mul(q_inv, qd, qe);
  const float two_sign = qe[0] < 0.0f ? -2.0f : 2.0f; /* q and -q: take the short way */
  /* The yaw gain is divided by yaw_w so the small-signal yaw loop keeps gain kp[2]. */
  const float k[3] = {kp[0], kp[1], yaw_w > 1e-4f ? kp[2] / yaw_w : kp[2]};
  for (int i = 0; i < 3; ++i) {
    rate_sp[i] = clampf(k[i] * two_sign * qe[i + 1], -rate_limit[i], rate_limit[i]);
  }
}

/* ---------------- complete controller ---------------- */
void qr_ctrl_config_default(qr_ctrl_config_t *cfg) {
  static const float kp[3] = QR_RATE_KP, ki[3] = QR_RATE_KI, kd[3] = QR_RATE_KD,
                     tf[3] = QR_RATE_TF, att_kp[3] = QR_ATT_KP;
  memset(cfg, 0, sizeof(*cfg));
  cfg->dt_rate = 1.0f / (float)QR_RATE_LOOP_HZ;
  cfg->inertia[0] = QR_DESIGN_JXX;
  cfg->inertia[1] = QR_DESIGN_JYY;
  cfg->inertia[2] = QR_DESIGN_JZZ;
  memcpy(cfg->rate_kp, kp, sizeof(kp));
  memcpy(cfg->rate_ki, ki, sizeof(ki));
  memcpy(cfg->rate_kd, kd, sizeof(kd));
  memcpy(cfg->rate_tf, tf, sizeof(tf));
  memcpy(cfg->att_kp, att_kp, sizeof(att_kp));
  cfg->gyro_lpf_hz = QR_GYRO_LPF_HZ;
  cfg->arm = QR_DESIGN_ARM;
  cfg->kf = QR_DESIGN_KF;
  cfg->km = QR_DESIGN_KM;
  cfg->rotor_speed_max = QR_DESIGN_W_MAX;

  /* Torque available about each axis with collective thrust held at hover:
     one rotor pair up by d, the other down by d (same as the MATLAB design). */
  const float f_hover = QR_DESIGN_MASS * QR_GRAVITY / 4.0f;
  const float f_max = cfg->kf * cfg->rotor_speed_max * cfg->rotor_speed_max;
  const float d = fminf(f_hover, f_max - f_hover);
  const float tau_max[3] = {4.0f * cfg->arm / sqrtf(2.0f) * d, 4.0f * cfg->arm / sqrtf(2.0f) * d,
                            4.0f * cfg->km / cfg->kf * d};
  for (int i = 0; i < 3; ++i) {
    cfg->rate_out_limit[i] = tau_max[i] / cfg->inertia[i];
    cfg->rate_i_limit[i] = 0.3f * cfg->rate_out_limit[i];
  }
  cfg->rate_limit[0] = cfg->rate_limit[1] = 3.8f; /* ~220 deg/s */
  cfg->rate_limit[2] = 1.5f;
}

void qr_ctrl_init(qr_ctrl_t *c, const qr_ctrl_config_t *cfg) {
  memset(c, 0, sizeof(*c));
  c->cfg = *cfg;
  for (int i = 0; i < 3; ++i) {
    qr_lpf1_init(&c->gyro_lpf[i], cfg->gyro_lpf_hz, cfg->dt_rate);
    qr_pid_init(&c->pid[i], cfg->rate_kp[i], cfg->rate_ki[i], cfg->rate_kd[i], cfg->rate_tf[i],
                cfg->dt_rate, cfg->rate_out_limit[i], cfg->rate_i_limit[i]);
  }
  qr_mixer_init(&c->mixer, cfg->arm, cfg->kf, cfg->km, cfg->rotor_speed_max);
}

void qr_ctrl_attitude_step(qr_ctrl_t *c, const float q[4], const float q_sp[4]) {
  qr_att_rate_setpoint(c->cfg.att_kp, c->cfg.rate_limit, q, q_sp, c->rate_sp);
}

void qr_ctrl_set_rate_setpoint(qr_ctrl_t *c, const float rate_sp[3]) {
  memcpy(c->rate_sp, rate_sp, sizeof(c->rate_sp));
}

void qr_ctrl_rate_step(qr_ctrl_t *c, const float gyro[3], float thrust, float rotor_cmd[4]) {
  for (int i = 0; i < 3; ++i) {
    const float w = qr_lpf1_update(&c->gyro_lpf[i], gyro[i]);
    const float alpha = qr_pid_update(&c->pid[i], c->rate_sp[i], w);
    c->torque_cmd[i] = c->cfg.inertia[i] * alpha;
  }
  c->saturated = qr_mixer_update(&c->mixer, thrust, c->torque_cmd, rotor_cmd);
}
