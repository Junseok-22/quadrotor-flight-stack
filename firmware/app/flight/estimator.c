#include "estimator.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "qr_ekf.h"
#include "queue.h"
#include "systime.h"
#include "task.h"

/* The simulator's sensor models (docs/conventions.md), which the filter is tuned to. */
static const qr_ekf_params_t kParams = {
    .gyro_noise = 1.8665e-4f,
    .accel_noise = 1.86e-3f,
    .gyro_bias_rw = 3.8785e-5f,
    .accel_bias_rw = 6.0e-3f,
    .gravity = 9.80665f,
    .gps_drift_sigma = {0.8f, 0.8f, 1.5f},
    .gps_drift_tau = 60.0f,
    .baro_drift_sigma = 0.3f,
    .baro_drift_tau = 100.0f,
    .mag_field = {0.0f, 22.0f, -42.0f},
    .gate_sigma = 5.0f,
};
static const float kGpsPosSigma[3] = {0.2f, 0.2f, 0.4f}, kGpsVelSigma[3] = {0.05f, 0.05f, 0.1f};
static const float kBaroSigma = 0.1f, kMagSigma = 0.4f;
static const float kGyroBias0 = 0.005f, kAccelBias0 = 0.05f;

static qr_ekf_t s_ekf; /* 12 kB: in .bss, not on a stack */
static bool s_started;
static est_out_t s_out_work;
static est_stats_t s_stats;
static float s_launch[3];
static uint32_t s_window_cycles, s_window_rejected; /* rate task only */
static volatile bool s_baro_new;
static volatile float s_baro_alt;
static StaticQueue_t s_box_ctl;
static uint8_t s_box_buf[sizeof(est_out_t)];
static QueueHandle_t s_box;

void est_init(void) { s_box = xQueueCreateStatic(1, sizeof(est_out_t), s_box_buf, &s_box_ctl); }

void est_baro(float altitude_m) {
  s_baro_alt = altitude_m;
  s_baro_new = true;
}

static void start(const float gyro[3], const float accel[3], const bridge_sensor_t *fr, float dt) {
  qr_ekf_nominal_t x0;
  memset(&x0, 0, sizeof x0);
  qr_ekf_align(accel, fr->mag, kParams.mag_field, x0.q);
  memcpy(x0.p, fr->gps_pos, sizeof x0.p);
  memcpy(x0.v, fr->gps_vel, sizeof x0.v);
  float sigma0[QR_EKF_N];
  memset(sigma0, 0, sizeof sigma0);
  for (int i = 0; i < 3; ++i) {
    sigma0[QR_EKF_P + i] = hypotf(kGpsPosSigma[i], kParams.gps_drift_sigma[i]);
    sigma0[QR_EKF_V + i] = kGpsVelSigma[i];
    sigma0[QR_EKF_BA + i] = kAccelBias0;
    sigma0[QR_EKF_BG + i] = kGyroBias0;
    sigma0[QR_EKF_DG + i] = kParams.gps_drift_sigma[i];
  }
  sigma0[QR_EKF_TH] = sigma0[QR_EKF_TH + 1] = 0.035f;
  sigma0[QR_EKF_TH + 2] = 0.05f;
  sigma0[QR_EKF_DB] = kParams.baro_drift_sigma;
  qr_ekf_init(&s_ekf, &kParams, &x0, sigma0);
  /* The fix is p + d_g + n with the drift estimate at 0: the position error starts
     exactly anti-correlated with the drift's. */
  for (int i = 0; i < 3; ++i) {
    const float c = -kParams.gps_drift_sigma[i] * kParams.gps_drift_sigma[i];
    s_ekf.P[(QR_EKF_P + i) * QR_EKF_N + QR_EKF_DG + i] = c;
    s_ekf.P[(QR_EKF_DG + i) * QR_EKF_N + QR_EKF_P + i] = c;
  }
  qr_ekf_predict(&s_ekf, gyro, accel, dt); /* stores the first sample */
  s_started = true;
}

static float quat_angle_deg(const float a[4], const float b[4]) {
  const float d = fabsf(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
  return 2.0f * acosf(d > 1.0f ? 1.0f : d) * 57.29578f;
}

void est_step(const float gyro[3], const float accel[3], float dt, const bridge_sensor_t *fr) {
  const uint32_t t0 = systime_cycles();
  est_out_t *o = &s_out_work;
  /* Arming: the first flight frame after the pre-flight phase (or the first frame at all
     when there is none) fixes home, the estimate the pre-flight phase converged to. */
  if (s_started && !o->armed && fr && !(fr->flags & BRIDGE_SENSOR_PREFLIGHT)) {
    memcpy(o->home, s_ekf.x.p, sizeof o->home);
    memcpy(s_launch, fr->pos, sizeof s_launch); /* truth: for the error report only */
    o->arm_time_us = fr->time_us;
    o->armed = true;
  }
  if (!s_started) {
    if (fr && (fr->flags & BRIDGE_SENSOR_GPS) && (fr->flags & BRIDGE_SENSOR_MAG)) start(gyro, accel, fr, dt);
    if (!s_started) return;
  } else {
    qr_ekf_predict(&s_ekf, gyro, accel, dt);
    ++s_stats.predicts;
    if (s_baro_new) {
      s_baro_new = false;
      (void)qr_ekf_update_baro(&s_ekf, s_baro_alt, kBaroSigma);
    }
    if (fr && (fr->flags & BRIDGE_SENSOR_MAG)) (void)qr_ekf_update_mag(&s_ekf, fr->mag, kMagSigma);
    if (fr && (fr->flags & BRIDGE_SENSOR_GPS)) {
      (void)qr_ekf_update_gps(&s_ekf, fr->gps_pos, fr->gps_vel, fr->gps_age, kGpsPosSigma, kGpsVelSigma);
    }
  }

  memcpy(o->p, s_ekf.x.p, sizeof o->p);
  memcpy(o->v, s_ekf.x.v, sizeof o->v);
  memcpy(o->q, s_ekf.x.q, sizeof o->q);
  memcpy(o->bg, s_ekf.x.bg, sizeof o->bg);
  memcpy(o->ba, s_ekf.x.ba, sizeof o->ba);
  for (int i = 0; i < 3; ++i) {
    o->pos_sigma[i] = sqrtf(s_ekf.P[(QR_EKF_P + i) * (QR_EKF_N + 1)]);
    o->att_sigma[i] = sqrtf(s_ekf.P[(QR_EKF_TH + i) * (QR_EKF_N + 1)]);
  }
  (void)xQueueOverwrite(s_box, o);

  s_stats.gps_fused = s_ekf.gps.fused;
  s_stats.gps_rejected = s_ekf.gps.rejected;
  s_stats.mag_fused = s_ekf.mag.fused;
  s_stats.mag_rejected = s_ekf.mag.rejected;
  s_stats.baro_fused = s_ekf.baro.fused;
  s_stats.baro_rejected = s_ekf.baro.rejected;
  const float *P = s_ekf.P;
  s_stats.pos_sigma = sqrtf(P[0] + P[QR_EKF_N + 1] + P[2 * QR_EKF_N + 2]);
  s_stats.att_sigma_deg =
      sqrtf(P[QR_EKF_TH * (QR_EKF_N + 1)] + P[(QR_EKF_TH + 1) * (QR_EKF_N + 1)] + P[(QR_EKF_TH + 2) * (QR_EKF_N + 1)]) *
      57.29578f;
  if (o->armed && fr && (fr->flags & BRIDGE_SENSOR_TRUTH)) {
    /* Navigation error relative to home: the truth's motion since arming against the
       estimate's (the GPS drift at arming is common to both and cancels). */
    float e2 = 0.0f;
    for (int i = 0; i < 3; ++i) {
      const float e = (fr->pos[i] - s_launch[i]) - (o->p[i] - o->home[i]);
      e2 += e * e;
    }
    const float e = sqrtf(e2), a = quat_angle_deg(o->q, fr->q);
    if (e > s_stats.pos_err_max) s_stats.pos_err_max = e;
    if (a > s_stats.att_err_max_deg) s_stats.att_err_max_deg = a;
  }
  const uint32_t c = systime_cycles() - t0;
  if (c > s_stats.cycles_max) s_stats.cycles_max = c;
  if (c > s_window_cycles) s_window_cycles = c;
}

void est_take_window(uint32_t *step_cycles_max, uint32_t *rejected) {
  const uint32_t rej = s_ekf.gps.rejected + s_ekf.mag.rejected + s_ekf.baro.rejected;
  *step_cycles_max = s_window_cycles;
  *rejected = rej - s_window_rejected;
  s_window_cycles = 0;
  s_window_rejected = rej;
}

bool est_get(est_out_t *out) { return s_box && xQueuePeek(s_box, out, 0) == pdTRUE; }

void est_get_stats(est_stats_t *out) {
  taskENTER_CRITICAL();
  *out = s_stats;
  taskEXIT_CRITICAL();
}

void est_benchmark(est_bench_t *out) {
  enum { N = 50 };
  /* On the real filter state, before it starts (cleared afterwards): a level vehicle,
     wide covariance, representative IMU and measurement values. */
  qr_ekf_nominal_t x0;
  memset(&x0, 0, sizeof x0);
  x0.q[0] = 1.0f;
  x0.p[2] = 10.0f;
  float sigma0[QR_EKF_N];
  for (int i = 0; i < QR_EKF_N; ++i) sigma0[i] = 0.5f;
  qr_ekf_init(&s_ekf, &kParams, &x0, sigma0);
  const float g[3] = {0.01f, -0.02f, 0.005f}, a[3] = {0.1f, -0.05f, 9.81f};
  const float mag[3] = {0.1f, 22.0f, -42.0f}, pos[3] = {0.1f, 0.0f, 10.0f}, vel[3] = {0.0f, 0.0f, 0.0f};
  qr_ekf_predict(&s_ekf, g, a, 1e-3f);
  uint32_t t0 = systime_cycles();
  for (int i = 0; i < N; ++i) qr_ekf_predict(&s_ekf, g, a, 1e-3f);
  out->predict = (systime_cycles() - t0) / N;
  t0 = systime_cycles();
  for (int i = 0; i < N; ++i) (void)qr_ekf_update_mag(&s_ekf, mag, kMagSigma);
  out->mag = (systime_cycles() - t0) / N;
  t0 = systime_cycles();
  for (int i = 0; i < N; ++i) (void)qr_ekf_update_gps(&s_ekf, pos, vel, 0.1f, kGpsPosSigma, kGpsVelSigma);
  out->gps = (systime_cycles() - t0) / N;
  t0 = systime_cycles();
  for (int i = 0; i < N; ++i) (void)qr_ekf_update_baro(&s_ekf, 10.0f, kBaroSigma);
  out->baro = (systime_cycles() - t0) / N;
  memset(&s_ekf, 0, sizeof s_ekf);
}
