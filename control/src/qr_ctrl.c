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
  float f_rp[4], f_y[4];
  for (int i = 0; i < 4; ++i) {
    f_rp[i] = 0.25f * thrust + (kSy[i] * torque[0] - kSx[i] * torque[1]) / (4.0f * m->a);
    f_y[i] = -kSpin[i] * torque[2] / (4.0f * m->km_over_kf);
  }

  float s = 1.0f; /* yaw scale */
  for (int i = 0; i < 4; ++i) {
    if (f_y[i] > 0.0f && f_rp[i] + f_y[i] > m->f_max) {
      s = fminf(s, fmaxf(0.0f, (m->f_max - f_rp[i]) / f_y[i]));
    } else if (f_y[i] < 0.0f && f_rp[i] + f_y[i] < 0.0f) {
      s = fminf(s, fmaxf(0.0f, -f_rp[i] / f_y[i]));
    }
  }

  bool saturated = s < 1.0f;
  for (int i = 0; i < 4; ++i) {
    float f = f_rp[i] + s * f_y[i];
    if (f < 0.0f || f > m->f_max) {
      f = clampf(f, 0.0f, m->f_max);
      saturated = true;
    }
    rotor_cmd[i] = sqrtf(f / m->kf);
  }
  return saturated;
}

/* ---------------- attitude ---------------- */
void qr_att_rate_setpoint(const float kp[3], const float rate_limit[3], const float q[4],
                          const float q_sp[4], float rate_sp[3]) {
  /* q_e = conj(q) * q_sp (Hamilton): rotation from current to desired, body frame. */
  const float w = q[0], x = -q[1], y = -q[2], z = -q[3];
  const float ew = w * q_sp[0] - x * q_sp[1] - y * q_sp[2] - z * q_sp[3];
  const float ev[3] = {
      w * q_sp[1] + x * q_sp[0] + y * q_sp[3] - z * q_sp[2],
      w * q_sp[2] - x * q_sp[3] + y * q_sp[0] + z * q_sp[1],
      w * q_sp[3] + x * q_sp[2] - y * q_sp[1] + z * q_sp[0],
  };
  const float two_sign = ew < 0.0f ? -2.0f : 2.0f; /* q and -q: take the short way */
  for (int i = 0; i < 3; ++i) {
    rate_sp[i] = clampf(kp[i] * two_sign * ev[i], -rate_limit[i], rate_limit[i]);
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
