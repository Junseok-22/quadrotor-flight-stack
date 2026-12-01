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

void qr_ekf_transition(const qr_ekf_nominal_t *x, const float g0[3], const float a0[3],
                       const float g1[3], const float a1[3], float dt, float Phi[N * N]) {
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
}

void qr_ekf_process_noise(const qr_ekf_params_t *prm, float dt, float Qd[N]) {
  for (int i = 0; i < 3; ++i) {
    Qd[QR_EKF_P + i] = 0.0f; /* accel noise reaches p as N^2 dt^3/3: ~1e-15 m^2 per step */
    Qd[QR_EKF_V + i] = prm->accel_noise * prm->accel_noise * dt;
    Qd[QR_EKF_TH + i] = prm->gyro_noise * prm->gyro_noise * dt;
    Qd[QR_EKF_BA + i] = prm->accel_bias_rw * prm->accel_bias_rw * dt;
    Qd[QR_EKF_BG + i] = prm->gyro_bias_rw * prm->gyro_bias_rw * dt;
  }
}

void qr_ekf_init(qr_ekf_t *f, const qr_ekf_params_t *prm, const qr_ekf_nominal_t *x0,
                 const float sigma0[N]) {
  memset(f, 0, sizeof *f);
  f->prm = *prm;
  f->x = *x0;
  qr_quat_normalize(f->x.q);
  for (int i = 0; i < N; ++i) f->P[i * N + i] = sigma0[i] * sigma0[i];
}

void qr_ekf_predict(qr_ekf_t *f, const float gyro[3], const float accel[3], float dt) {
  if (f->have_prev) {
    float *Phi = f->scratch[0], *T = f->scratch[1];
    float Qd[N];
    qr_ekf_transition(&f->x, f->gyro_prev, f->accel_prev, gyro, accel, dt, Phi);
    qr_ekf_propagate_nominal(&f->x, f->gyro_prev, f->accel_prev, gyro, accel, f->prm.gravity, dt);

    /* P = Phi P Phi^T + Qd, then symmetrized. */
    for (int i = 0; i < N; ++i) {
      for (int j = 0; j < N; ++j) {
        float acc = 0.0f;
        for (int k = 0; k < N; ++k) acc += Phi[i * N + k] * f->P[k * N + j];
        T[i * N + j] = acc;
      }
    }
    qr_ekf_process_noise(&f->prm, dt, Qd);
    for (int i = 0; i < N; ++i) {
      for (int j = i; j < N; ++j) {
        float acc = 0.0f;
        for (int k = 0; k < N; ++k) acc += T[i * N + k] * Phi[j * N + k];
        if (i == j) acc += Qd[i];
        f->P[i * N + j] = acc;
        f->P[j * N + i] = acc;
      }
    }
  }
  memcpy(f->gyro_prev, gyro, sizeof f->gyro_prev);
  memcpy(f->accel_prev, accel, sizeof f->accel_prev);
  f->have_prev = true;
}
