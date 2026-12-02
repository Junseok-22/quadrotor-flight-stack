#include "qr_fdi.h"

#include <math.h>
#include <string.h>

void qr_fdi_config_default(qr_fdi_config_t *c) {
  memset(c, 0, sizeof *c);
  c->dt = 1e-3f;
  c->inertia[0] = 0.0082f;
  c->inertia[1] = 0.0082f;
  c->inertia[2] = 0.0149f;
  c->k_thrust = 6.8e-6f;
  c->k_moment = 1.1e-7f;
  c->motor_tau = 0.03f;
  c->rotor_speed_max = 1100.0f;
  const float d = 0.17f / sqrtf(2.0f); /* X layout: FL, FR, RR, RL */
  const float pos[4][2] = {{d, d}, {d, -d}, {-d, -d}, {-d, d}};
  const float spin[4] = {-1.0f, 1.0f, -1.0f, 1.0f};
  memcpy(c->rotor_pos, pos, sizeof pos);
  memcpy(c->spin, spin, sizeof spin);
  c->drag_rot = 1e-4f;
  c->window = 30;
  c->threshold_n = 0.5f;
  c->min_cos = 0.95f;
  c->persist = 10;
}

void qr_fdi_init(qr_fdi_t *f, const qr_fdi_config_t *c, float hover_rotor_speed) {
  memset(f, 0, sizeof *f);
  f->cfg = *c;
  if (f->cfg.window > QR_FDI_MAX_WINDOW) f->cfg.window = QR_FDI_MAX_WINDOW;
  if (f->cfg.window < 2) f->cfg.window = 2;
  for (int i = 0; i < 4; ++i) f->rotor_speed[i] = hover_rotor_speed;
  f->failed = -1;
  f->candidate = -1;
}

/* Torque signature of a unit thrust LOSS on rotor i: -[y_i, -x_i, -s_i k_m/k_f]. */
static void signature(const qr_fdi_config_t *c, int i, float a[3]) {
  a[0] = -c->rotor_pos[i][1];
  a[1] = c->rotor_pos[i][0];
  a[2] = c->spin[i] * c->k_moment / c->k_thrust;
}

int qr_fdi_step(qr_fdi_t *f, const float gyro[3], const float cmd[4]) {
  const qr_fdi_config_t *c = &f->cfg;
  const int N = c->window;

  /* Predicted angular acceleration from the model's rotor speeds (before this sample's
     command takes effect, as in the plant). */
  float fz[4], tau[3] = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < 4; ++i) {
    fz[i] = c->k_thrust * f->rotor_speed[i] * f->rotor_speed[i];
    tau[0] += c->rotor_pos[i][1] * fz[i];
    tau[1] -= c->rotor_pos[i][0] * fz[i];
    tau[2] -= c->spin[i] * c->k_moment * f->rotor_speed[i] * f->rotor_speed[i];
  }
  const float *J = c->inertia;
  const float w[3] = {gyro[0], gyro[1], gyro[2]};
  const float Jw[3] = {J[0] * w[0], J[1] * w[1], J[2] * w[2]};
  const float wxJw[3] = {w[1] * Jw[2] - w[2] * Jw[1], w[2] * Jw[0] - w[0] * Jw[2], w[0] * Jw[1] - w[1] * Jw[0]};
  float dw[3];
  for (int k = 0; k < 3; ++k) dw[k] = (tau[k] - c->drag_rot * w[k] - wxJw[k]) / J[k] * c->dt;

  /* Motor lag, exact for a command held over the sample. */
  const float a = expf(-c->dt / c->motor_tau);
  for (int i = 0; i < 4; ++i) {
    float u = cmd[i] < 0.0f ? 0.0f : (cmd[i] > c->rotor_speed_max ? c->rotor_speed_max : cmd[i]);
    f->rotor_speed[i] = u + (f->rotor_speed[i] - u) * a;
  }

  /* Windows: the rate measured N samples back, and the change predicted since: the sum
     of the predictions for the N intervals in between (this sample's is added after). */
  const uint32_t n = f->n;
  for (int k = 0; k < 3; ++k) f->omega_hist[n % (uint32_t)(N + 1)][k] = w[k];
  const bool full = n >= (uint32_t)N;
  float r[3] = {0.0f, 0.0f, 0.0f};
  if (full) {
    const uint32_t old = (n - (uint32_t)N) % (uint32_t)(N + 1);
    const float T = (float)N * c->dt;
    for (int k = 0; k < 3; ++k) {
      const float measured = w[k] - f->omega_hist[old][k];
      r[k] = J[k] * (measured - f->pred_sum[k]) / T; /* average torque the rotors didn't give */
      f->residual_torque[k] = r[k];
    }
  }
  const uint32_t pslot = n % (uint32_t)N;
  for (int k = 0; k < 3; ++k) {
    if (full) f->pred_sum[k] -= f->pred_hist[pslot][k];
    f->pred_hist[pslot][k] = dw[k];
    f->pred_sum[k] += dw[k];
  }
  if (full && n % 1024u == 0u) { /* re-sum now and then: no rounding drift in the running sum */
    for (int k = 0; k < 3; ++k) {
      float acc = 0.0f;
      for (int j = 0; j < N; ++j) acc += f->pred_hist[j][k];
      f->pred_sum[k] = acc;
    }
  }
  f->n = n + 1u;
  if (!full) return f->failed;

  /* Which rotor explains it: least-squares shortfall per signature, and the fit. */
  const float rn = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
  int best = -1;
  float best_cos = -1.0f;
  for (int i = 0; i < 4; ++i) {
    float s[3];
    signature(c, i, s);
    const float ss = s[0] * s[0] + s[1] * s[1] + s[2] * s[2];
    const float rs = r[0] * s[0] + r[1] * s[1] + r[2] * s[2];
    f->shortfall[i] = rs / ss;
    const float cosv = rn > 0.0f ? rs / (rn * sqrtf(ss)) : 0.0f;
    if (cosv > best_cos) {
      best_cos = cosv;
      best = i;
    }
  }
  if (f->failed >= 0) return f->failed;
  const bool fits = best >= 0 && best_cos >= c->min_cos && f->shortfall[best] >= c->threshold_n;
  if (fits && best == f->candidate) {
    if (++f->streak >= c->persist) f->failed = best;
  } else {
    f->candidate = fits ? best : -1;
    f->streak = fits ? 1 : 0;
  }
  return f->failed;
}
