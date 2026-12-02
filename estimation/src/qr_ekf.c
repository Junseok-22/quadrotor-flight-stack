#include "qr_ekf.h"

#include <math.h>
#include <string.h>

#include "qr_math.h"

#define N QR_EKF_N

/* ---- small helpers ---- */

void qr_quat_mul(const float a[4], const float b[4], float out[4]) {
  const float w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
  const float x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
  const float y = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
  const float z = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
  out[0] = w;
  out[1] = x;
  out[2] = y;
  out[3] = z;
}

void qr_quat_exp(const float r[3], float q[4]) {
  const float th2 = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
  float c, s; /* cos(th/2), sin(th/2)/th */
  if (th2 < 1e-8f) {
    c = 1.0f - th2 / 8.0f;
    s = 0.5f - th2 / 48.0f;
  } else {
    const float th = sqrtf(th2);
    c = cosf(0.5f * th);
    s = sinf(0.5f * th) / th;
  }
  q[0] = c;
  q[1] = s * r[0];
  q[2] = s * r[1];
  q[3] = s * r[2];
}

void qr_quat_normalize(float q[4]) {
  const float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  for (int i = 0; i < 4; ++i) q[i] /= n;
}

static void mat3_vec(const float M[9], const float v[3], float out[3]) {
  for (int i = 0; i < 3; ++i) out[i] = M[3 * i] * v[0] + M[3 * i + 1] * v[1] + M[3 * i + 2] * v[2];
}

static void mat3_mul(const float A[9], const float B[9], float out[9]) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      out[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
    }
  }
}

static void skew(const float v[3], float S[9]) {
  S[0] = 0.0f;  S[1] = -v[2]; S[2] = v[1];
  S[3] = v[2];  S[4] = 0.0f;  S[5] = -v[0];
  S[6] = -v[1]; S[7] = v[0];  S[8] = 0.0f;
}

/* Phi[row0.., col0..] = s * M (3 x 3 block). */
static void put_block(float Phi[N * N], int row0, int col0, const float M[9], float s) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) Phi[(row0 + i) * N + col0 + j] = s * M[3 * i + j];
  }
}

static void put_diag(float Phi[N * N], int row0, int col0, float s) {
  for (int i = 0; i < 3; ++i) Phi[(row0 + i) * N + col0 + i] = s;
}

/* The rotation over one interval from the bias-corrected rates at its ends: the
 * trapezoidal rotation vector plus the second-order coning term (Bortz / Savage). */
static void interval_rotation(const float w0[3], const float w1[3], float dt, float th[3]) {
  float c[3];
  qr_v3_cross(w0, w1, c);
  for (int i = 0; i < 3; ++i) th[i] = 0.5f * (w0[i] + w1[i]) * dt + (dt * dt / 12.0f) * c[i];
}

/* ---- prediction ---- */

void qr_ekf_propagate_nominal(qr_ekf_nominal_t *x, const float g0[3], const float a0[3],
                              const float g1[3], const float a1[3], float gravity, float dt) {
  float w0[3], w1[3], f0[3], f1[3];
  for (int i = 0; i < 3; ++i) {
    w0[i] = g0[i] - x->bg[i];
    w1[i] = g1[i] - x->bg[i];
    f0[i] = a0[i] - x->ba[i];
    f1[i] = a1[i] - x->ba[i];
  }
  float th[3], dq[4], q1[4], R0[9], R1[9];
  interval_rotation(w0, w1, dt, th);
  qr_quat_exp(th, dq);
  qr_quat_mul(x->q, dq, q1);
  qr_quat_normalize(q1);
  qr_quat_to_rot(x->q, R0);
  qr_quat_to_rot(q1, R1);

  /* World acceleration at both ends; linear in between: exact for v, and p gets the
   * matching dt^2 (a0/3 + a1/6). */
  float acc0[3], acc1[3];
  mat3_vec(R0, f0, acc0);
  mat3_vec(R1, f1, acc1);
  acc0[2] -= gravity;
  acc1[2] -= gravity;
  for (int i = 0; i < 3; ++i) {
    x->p[i] += x->v[i] * dt + dt * dt * (acc0[i] / 3.0f + acc1[i] / 6.0f);
    x->v[i] += 0.5f * (acc0[i] + acc1[i]) * dt;
  }
  memcpy(x->q, q1, sizeof q1);
}

/* Gauss-Markov drift over dt: decay factor; 1 (a constant) when the drift isn't modelled. */
static float gm_decay(float sigma, float tau, float dt) { return sigma > 0.0f ? expf(-dt / tau) : 1.0f; }

static void transition_core(const qr_ekf_nominal_t *x, const float g0[3], const float a0[3],
                            const float g1[3], const float a1[3], float dt, const float decay[4],
                            float Phi[N * N]);

void qr_ekf_transition(const qr_ekf_params_t *prm, const qr_ekf_nominal_t *x, const float g0[3],
                       const float a0[3], const float g1[3], const float a1[3], float dt,
                       float Phi[N * N]) {
  float decay[4];
  for (int i = 0; i < 3; ++i) decay[i] = gm_decay(prm->gps_drift_sigma[i], prm->gps_drift_tau, dt);
  decay[3] = gm_decay(prm->baro_drift_sigma, prm->baro_drift_tau, dt);
  transition_core(x, g0, a0, g1, a1, dt, decay, Phi);
}

static void transition_core(const qr_ekf_nominal_t *x, const float g0[3], const float a0[3],
                            const float g1[3], const float a1[3], float dt, const float decay[4],
                            float Phi[N * N]) {
  float w0[3], w1[3], f0[3], f1[3];
  for (int i = 0; i < 3; ++i) {
    w0[i] = g0[i] - x->bg[i];
    w1[i] = g1[i] - x->bg[i];
    f0[i] = a0[i] - x->ba[i];
    f1[i] = a1[i] - x->ba[i];
  }
  float th[3], dq[4], q1[4], R0[9], R1[9], Rth[9];
  interval_rotation(w0, w1, dt, th);
  qr_quat_exp(th, dq);
  qr_quat_mul(x->q, dq, q1);
  qr_quat_to_rot(x->q, R0);
  qr_quat_to_rot(q1, R1);
  qr_quat_to_rot(dq, Rth);

  /* Mean world specific force s and mean body-to-world rotation Rm over the interval.
   * A body-frame attitude error dth0 at the start tilts the world acceleration by
   * -[s]x R0 dth0 (the error rotates with the body, so in the world frame it is fixed). */
  float s0[3], s1[3], s[3], S[9], A[9], Rm[9];
  mat3_vec(R0, f0, s0);
  mat3_vec(R1, f1, s1);
  for (int i = 0; i < 3; ++i) s[i] = 0.5f * (s0[i] + s1[i]);
  skew(s, S);
  mat3_mul(S, R0, A); /* [s]x R0 */
  for (int i = 0; i < 9; ++i) Rm[i] = 0.5f * (R0[i] + R1[i]);

  memset(Phi, 0, sizeof(float) * N * N);
  for (int i = 0; i < N; ++i) Phi[i * N + i] = 1.0f;
  const float dt2 = 0.5f * dt * dt;
  put_diag(Phi, QR_EKF_P, QR_EKF_V, dt);
  put_block(Phi, QR_EKF_P, QR_EKF_TH, A, -dt2);
  put_block(Phi, QR_EKF_P, QR_EKF_BA, Rm, -dt2);
  put_block(Phi, QR_EKF_V, QR_EKF_TH, A, -dt);
  put_block(Phi, QR_EKF_V, QR_EKF_BA, Rm, -dt);
  put_block(Phi, QR_EKF_V, QR_EKF_BG, A, dt2);
  /* dth1 = exp(-[th]x) dth0 - dbg dt: the error, fixed in the world, seen from the
   * body after it turned by th. */
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) Phi[(QR_EKF_TH + i) * N + QR_EKF_TH + j] = Rth[3 * j + i];
  }
  put_diag(Phi, QR_EKF_TH, QR_EKF_BG, -dt);
  for (int i = 0; i < 3; ++i) Phi[(QR_EKF_DG + i) * N + QR_EKF_DG + i] = decay[i];
  Phi[QR_EKF_DB * N + QR_EKF_DB] = decay[3];
}

/* Phi's structural non-zeros: which error states each one couples to (docs/ekf.md). */
static bool phi_nonzero(int i, int k) {
  const int bi = i / 3 * 3, bk = k / 3 * 3;
  if (i == k) return true;
  if (i >= QR_EKF_BA) return false; /* biases and drifts: diagonal only */
  switch (bi) {
    case QR_EKF_P: return (bk == QR_EKF_V && k - bk == i - bi) || bk == QR_EKF_TH || bk == QR_EKF_BA;
    case QR_EKF_V: return bk == QR_EKF_TH || bk == QR_EKF_BA || bk == QR_EKF_BG;
    case QR_EKF_TH: return bk == QR_EKF_TH || (bk == QR_EKF_BG && k - bk == i - bi);
    default: return false;
  }
}

void qr_ekf_process_noise(const qr_ekf_params_t *prm, float dt, float Qd[N]) {
  for (int i = 0; i < 3; ++i) {
    Qd[QR_EKF_P + i] = 0.0f; /* accel noise reaches p as N^2 dt^3/3: ~1e-15 m^2 per step */
    Qd[QR_EKF_V + i] = prm->accel_noise * prm->accel_noise * dt;
    Qd[QR_EKF_TH + i] = prm->gyro_noise * prm->gyro_noise * dt;
    Qd[QR_EKF_BA + i] = prm->accel_bias_rw * prm->accel_bias_rw * dt;
    Qd[QR_EKF_BG + i] = prm->gyro_bias_rw * prm->gyro_bias_rw * dt;
    /* Gauss-Markov: e <- a e + w with var(w) = sigma^2 (1 - a^2), so the spread stays sigma. */
    const float a = gm_decay(prm->gps_drift_sigma[i], prm->gps_drift_tau, dt);
    Qd[QR_EKF_DG + i] = prm->gps_drift_sigma[i] * prm->gps_drift_sigma[i] * (1.0f - a * a);
  }
  const float a = gm_decay(prm->baro_drift_sigma, prm->baro_drift_tau, dt);
  Qd[QR_EKF_DB] = prm->baro_drift_sigma * prm->baro_drift_sigma * (1.0f - a * a);
}

void qr_ekf_init(qr_ekf_t *f, const qr_ekf_params_t *prm, const qr_ekf_nominal_t *x0,
                 const float sigma0[N]) {
  memset(f, 0, sizeof *f);
  f->prm = *prm;
  f->x = *x0;
  qr_quat_normalize(f->x.q);
  for (int i = 0; i < N; ++i) f->P[i * N + i] = sigma0[i] * sigma0[i];
  for (int i = 0; i < N; ++i) {
    f->nzn[i] = 0;
    for (int k = 0; k < N; ++k) {
      if (phi_nonzero(i, k)) f->nzc[i][f->nzn[i]++] = (uint8_t)k;
    }
  }
}

static void record_history(qr_ekf_t *f) {
  const uint32_t k = f->hist_n % QR_EKF_HIST;
  f->hist_t[k] = f->t;
  for (int i = 0; i < 3; ++i) {
    f->hist_p[k][i] = f->x.p[i] - f->corr_p[i];
    f->hist_v[k][i] = f->x.v[i] - f->corr_v[i];
  }
  ++f->hist_n;
}

void qr_ekf_predict(qr_ekf_t *f, const float gyro[3], const float accel[3], float dt) {
  if (f->have_prev) {
    float *Phi = f->scratch[0], *T = f->scratch[1];
    if (dt != f->cached_dt) { /* per-dt constants: no expf on the usual fixed rate */
      f->cached_dt = dt;
      for (int i = 0; i < 3; ++i) f->decay[i] = gm_decay(f->prm.gps_drift_sigma[i], f->prm.gps_drift_tau, dt);
      f->decay[3] = gm_decay(f->prm.baro_drift_sigma, f->prm.baro_drift_tau, dt);
      qr_ekf_process_noise(&f->prm, dt, f->Qd);
    }
    transition_core(&f->x, f->gyro_prev, f->accel_prev, gyro, accel, dt, f->decay, Phi);
    qr_ekf_propagate_nominal(&f->x, f->gyro_prev, f->accel_prev, gyro, accel, f->prm.gravity, dt);
    /* The drifts' conditional means decay toward zero. */
    for (int i = 0; i < 3; ++i) f->x.dg[i] *= f->decay[i];
    f->x.db *= f->decay[3];
    f->t += dt;

    /* P = Phi P Phi^T + Qd, then symmetrized. Phi has 76 structural non-zeros of 361
     * (identity blocks, the rotation, the couplings), so both products run over each
     * row's non-zero columns only: ~2,200 multiply-adds instead of 13,700. */
    uint8_t(*nzc)[N] = f->nzc;
    const uint8_t *nzn = f->nzn;
    for (int i = 0; i < N; ++i) {
      for (int j = 0; j < N; ++j) {
        float acc = 0.0f;
        for (int m = 0; m < nzn[i]; ++m) acc += Phi[i * N + nzc[i][m]] * f->P[nzc[i][m] * N + j];
        T[i * N + j] = acc;
      }
    }
    for (int i = 0; i < N; ++i) {
      for (int j = i; j < N; ++j) {
        float acc = 0.0f;
        for (int m = 0; m < nzn[j]; ++m) acc += T[i * N + nzc[j][m]] * Phi[j * N + nzc[j][m]];
        if (i == j) acc += f->Qd[i];
        f->P[i * N + j] = acc;
        f->P[j * N + i] = acc;
      }
    }
  }
  memcpy(f->gyro_prev, gyro, sizeof f->gyro_prev);
  memcpy(f->accel_prev, accel, sizeof f->accel_prev);
  f->have_prev = true;
  record_history(f);
}

/* ---- measurement updates ---- */

/* Fuse one scalar measurement z with z_pred + h dx + noise(r), given its innovation
 * y = z - z_pred against the nominal state. Sequential scalar updates with independent
 * noise are exact, and need no matrix inverse: K = P h^T / S. f->dx accumulates the
 * error-state estimate across the components of one update; it is injected at the end. */
static bool fuse(qr_ekf_t *f, const float h[N], float y, float r, qr_ekf_counts_t *c) {
  /* h has 2-9 non-zeros: P h^T over those columns only. */
  uint8_t nz[N];
  int nn = 0;
  for (int j = 0; j < N; ++j) {
    if (h[j] != 0.0f) nz[nn++] = (uint8_t)j;
  }
  float Ph[N];
  float hPh = 0.0f, hdx = 0.0f;
  for (int i = 0; i < N; ++i) {
    float acc = 0.0f;
    for (int m = 0; m < nn; ++m) acc += f->P[i * N + nz[m]] * h[nz[m]];
    Ph[i] = acc;
  }
  for (int m = 0; m < nn; ++m) {
    hPh += h[nz[m]] * Ph[nz[m]];
    hdx += h[nz[m]] * f->dx[nz[m]];
  }
  const float S = hPh + r;
  const float e = y - hdx; /* innovation against the estimate so far */
  const float gate = f->prm.gate_sigma;
  if (gate > 0.0f && e * e > gate * gate * S) {
    ++c->rejected;
    return false;
  }
  for (int i = 0; i < N; ++i) f->dx[i] += Ph[i] / S * e;
  for (int i = 0; i < N; ++i) {
    for (int j = i; j < N; ++j) {
      const float v = f->P[i * N + j] - Ph[i] * Ph[j] / S;
      f->P[i * N + j] = v;
      f->P[j * N + i] = v;
    }
  }
  ++c->fused;
  return true;
}

/* Inject the error-state estimate into the nominal state, then reset it to zero. The
 * attitude reset turns the covariance with it: P <- G P G^T, G = I - [dth/2]x on the
 * attitude block (Sola 2017, 7.2). */
static void inject(qr_ekf_t *f) {
  const float *dx = f->dx;
  for (int i = 0; i < 3; ++i) {
    f->x.p[i] += dx[QR_EKF_P + i];
    f->x.v[i] += dx[QR_EKF_V + i];
    f->x.ba[i] += dx[QR_EKF_BA + i];
    f->x.bg[i] += dx[QR_EKF_BG + i];
    f->x.dg[i] += dx[QR_EKF_DG + i];
  }
  f->x.db += dx[QR_EKF_DB];
  float dq[4], q[4];
  qr_quat_exp(dx + QR_EKF_TH, dq);
  qr_quat_mul(f->x.q, dq, q);
  qr_quat_normalize(q);
  memcpy(f->x.q, q, sizeof q);
  /* The history is where the filter now thinks the vehicle was: the whole ring moves
     with the correction (through the running sums it is stored against). */
  for (int i = 0; i < 3; ++i) {
    f->corr_p[i] += dx[QR_EKF_P + i];
    f->corr_v[i] += dx[QR_EKF_V + i];
  }

  float half[3] = {0.5f * dx[QR_EKF_TH], 0.5f * dx[QR_EKF_TH + 1], 0.5f * dx[QR_EKF_TH + 2]};
  float G[9];
  skew(half, G);
  for (int i = 0; i < 9; ++i) G[i] = -G[i];
  G[0] += 1.0f;
  G[4] += 1.0f;
  G[8] += 1.0f;
  float *P = f->P, rows[3][N];
  for (int i = 0; i < 3; ++i) /* rows: G P */
    for (int j = 0; j < N; ++j)
      rows[i][j] = G[3 * i] * P[(QR_EKF_TH) * N + j] + G[3 * i + 1] * P[(QR_EKF_TH + 1) * N + j] +
                   G[3 * i + 2] * P[(QR_EKF_TH + 2) * N + j];
  for (int i = 0; i < 3; ++i) memcpy(&P[(QR_EKF_TH + i) * N], rows[i], sizeof rows[i]);
  for (int j = 0; j < N; ++j) { /* columns: (G P) G^T */
    float c[3];
    for (int i = 0; i < 3; ++i)
      c[i] = P[j * N + QR_EKF_TH] * G[3 * i] + P[j * N + QR_EKF_TH + 1] * G[3 * i + 1] +
             P[j * N + QR_EKF_TH + 2] * G[3 * i + 2];
    for (int i = 0; i < 3; ++i) P[j * N + QR_EKF_TH + i] = c[i];
  }
  memset(f->dx, 0, sizeof f->dx);
}

/* The history entry nearest to `age` seconds before the latest sample (the oldest one
 * kept if the history is shorter). */
static uint32_t history_at(const qr_ekf_t *f, float age) {
  const uint32_t n = f->hist_n < QR_EKF_HIST ? f->hist_n : QR_EKF_HIST;
  const float target = f->t - age;
  uint32_t best = (f->hist_n - 1u) % QR_EKF_HIST;
  for (uint32_t back = 0; back < n; ++back) {
    const uint32_t k = (f->hist_n - 1u - back) % QR_EKF_HIST;
    best = k;
    if (f->hist_t[k] <= target + 1e-4f) break;
  }
  return best;
}

/* Lock-out recovery: shift position and velocity so the fix (taken at history entry k)
 * matches, and give them the fix's uncertainty with no correlations. The history moves
 * with them (through the correction sums), as for any correction. */
static void gps_reset(qr_ekf_t *f, uint32_t k, const float pos[3], const float vel[3], const float pos_sigma[3],
                      const float vel_sigma[3]) {
  for (int i = 0; i < 3; ++i) {
    const float dp = pos[i] - (f->hist_p[k][i] + f->corr_p[i] + f->x.dg[i]);
    const float dv = vel[i] - (f->hist_v[k][i] + f->corr_v[i]);
    f->x.p[i] += dp;
    f->x.v[i] += dv;
    f->corr_p[i] += dp;
    f->corr_v[i] += dv;
  }
  for (int r = 0; r < 6; ++r) {
    const int row = r < 3 ? QR_EKF_P + r : QR_EKF_V + r - 3;
    for (int j = 0; j < N; ++j) {
      f->P[row * N + j] = 0.0f;
      f->P[j * N + row] = 0.0f;
    }
  }
  for (int i = 0; i < 3; ++i) {
    const float dg = f->P[(QR_EKF_DG + i) * (N + 1)];
    f->P[(QR_EKF_P + i) * (N + 1)] = pos_sigma[i] * pos_sigma[i] + dg; /* the fix, drift included */
    f->P[(QR_EKF_V + i) * (N + 1)] = vel_sigma[i] * vel_sigma[i];
  }
  f->gps_reject_streak = 0;
  ++f->gps_resets;
}

int qr_ekf_update_gps(qr_ekf_t *f, const float pos[3], const float vel[3], float age,
                      const float pos_sigma[3], const float vel_sigma[3]) {
  const uint32_t rejected = f->gps.rejected;
  if (f->hist_n == 0) return 0;
  const uint32_t k = history_at(f, age);
  /* The fix describes the state `tau` ago. It is compared with the filter's (corrected)
   * past state, and the measurement rows map today's error state back to then, to first
   * order in tau, through the error dynamics:
   *   dv_then = dv_now + tau (R [f]x dth + R dba)
   *   dp_then = dp_now - tau dv_now + tau^2/2 (R [f]x dth + R dba)
   * with f the latest bias-corrected specific force. */
  const float tau = f->t - f->hist_t[k];
  float R[9], fb[3], Sf[9], RS[9];
  qr_quat_to_rot(f->x.q, R);
  for (int i = 0; i < 3; ++i) fb[i] = f->accel_prev[i] - f->x.ba[i];
  skew(fb, Sf);
  mat3_mul(R, Sf, RS);
  const float t2 = 0.5f * tau * tau;
  memset(f->dx, 0, sizeof f->dx);
  const uint32_t rejected_before_pos = f->gps.rejected;
  for (int i = 0; i < 3; ++i) {
    float h[N] = {0};
    h[QR_EKF_P + i] = 1.0f;
    h[QR_EKF_V + i] = -tau;
    for (int j = 0; j < 3; ++j) {
      h[QR_EKF_TH + j] = t2 * RS[3 * i + j];
      h[QR_EKF_BA + j] = t2 * R[3 * i + j];
    }
    h[QR_EKF_DG + i] = 1.0f;
    (void)fuse(f, h, pos[i] - (f->hist_p[k][i] + f->corr_p[i] + f->x.dg[i]), pos_sigma[i] * pos_sigma[i], &f->gps);
  }
  for (int i = 0; i < 3; ++i) {
    float h[N] = {0};
    h[QR_EKF_V + i] = 1.0f;
    for (int j = 0; j < 3; ++j) {
      h[QR_EKF_TH + j] = tau * RS[3 * i + j];
      h[QR_EKF_BA + j] = tau * R[3 * i + j];
    }
    (void)fuse(f, h, vel[i] - (f->hist_v[k][i] + f->corr_v[i]), vel_sigma[i] * vel_sigma[i], &f->gps);
  }
  inject(f);
  f->gps_reject_streak = f->gps.rejected != rejected_before_pos ? f->gps_reject_streak + 1u : 0u;
  if (f->gps_reject_streak >= QR_EKF_GPS_RESET_FIXES) gps_reset(f, k, pos, vel, pos_sigma, vel_sigma);
  return (int)(f->gps.rejected - rejected);
}

int qr_ekf_update_baro(qr_ekf_t *f, float altitude, float sigma) {
  const uint32_t rejected = f->baro.rejected;
  memset(f->dx, 0, sizeof f->dx);
  float h[N] = {0};
  h[QR_EKF_P + 2] = 1.0f;
  h[QR_EKF_DB] = 1.0f;
  (void)fuse(f, h, altitude - (f->x.p[2] + f->x.db), sigma * sigma, &f->baro);
  inject(f);
  return (int)(f->baro.rejected - rejected);
}

int qr_ekf_update_mag(qr_ekf_t *f, const float mag[3], float sigma) {
  const uint32_t rejected = f->mag.rejected;
  /* z = R_true^T m = (I - [dth]x) R^T m = R^T m + [R^T m]x dth. */
  float R[9], Rt[9], mb[3], S[9];
  qr_quat_to_rot(f->x.q, R);
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) Rt[3 * i + j] = R[3 * j + i];
  mat3_vec(Rt, f->prm.mag_field, mb);
  skew(mb, S);
  memset(f->dx, 0, sizeof f->dx);
  for (int i = 0; i < 3; ++i) {
    float h[N] = {0};
    for (int j = 0; j < 3; ++j) h[QR_EKF_TH + j] = S[3 * i + j];
    (void)fuse(f, h, mag[i] - mb[i], sigma * sigma, &f->mag);
  }
  inject(f);
  return (int)(f->mag.rejected - rejected);
}

/* ---- initial alignment ---- */

void qr_ekf_align(const float accel[3], const float mag[3], const float mag_field[3], float q[4]) {
  /* At rest the accelerometer reads R^T g e_z = g [-sin(pitch), sin(roll) cos(pitch),
   * cos(roll) cos(pitch)] (ZYX Euler angles). */
  const float roll = atan2f(accel[1], accel[2]);
  const float pitch = atan2f(-accel[0], sqrtf(accel[1] * accel[1] + accel[2] * accel[2]));
  /* Level the field reading, Ry(pitch) Rx(roll) m_b = Rz(yaw)^T m_w: its horizontal
   * direction lags the world field's by the heading. */
  const float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch);
  const float my = cr * mag[1] - sr * mag[2];
  const float mz = sr * mag[1] + cr * mag[2];
  const float mx = cp * mag[0] + sp * mz;
  const float yaw = atan2f(mag_field[1], mag_field[0]) - atan2f(my, mx);
  const float rz[3] = {0.0f, 0.0f, yaw}, ry[3] = {0.0f, pitch, 0.0f}, rx[3] = {roll, 0.0f, 0.0f};
  float qz[4], qy[4], qx[4], t[4];
  qr_quat_exp(rz, qz);
  qr_quat_exp(ry, qy);
  qr_quat_exp(rx, qx);
  qr_quat_mul(qz, qy, t);
  qr_quat_mul(t, qx, q);
  qr_quat_normalize(q);
}
