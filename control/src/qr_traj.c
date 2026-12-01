#include "qr_traj.h"

#include <math.h>

float qr_traj_duration(const qr_traj_t *tr) {
  float d = 0.0f;
  for (int i = 0; i < tr->n; ++i) d += tr->seg[i].duration;
  return d;
}

bool qr_traj_eval(const qr_traj_t *tr, float t, float p[3], float v[3], float a[3]) {
  if (tr->n == 0) return false;
  const float total = qr_traj_duration(tr);
  int i = 0;
  float tau;
  if (t <= 0.0f) {
    tau = 0.0f;
  } else if (!tr->periodic && t >= total) {
    i = tr->n - 1;
    tau = 1.0f;
  } else {
    if (tr->periodic) t = fmodf(t, total);
    float t0 = 0.0f;
    while (i < tr->n - 1 && t >= t0 + tr->seg[i].duration) t0 += tr->seg[i++].duration;
    tau = (t - t0) / tr->seg[i].duration;
    if (tau > 1.0f) tau = 1.0f;
  }
  const qr_traj_seg_t *s = &tr->seg[i];
  const float inv = 1.0f / s->duration;
  const bool held = !tr->periodic && t >= total; /* at rest at the end point */
  for (int ax = 0; ax < 3; ++ax) {
    const float *c = s->c[ax];
    /* Horner, value and the first two derivatives in tau. */
    float f = c[7], df = 0.0f, ddf = 0.0f;
    for (int k = 6; k >= 0; --k) {
      ddf = ddf * tau + 2.0f * df;
      df = df * tau + f;
      f = f * tau + c[k];
    }
    if (p) p[ax] = f;
    if (v) v[ax] = held ? 0.0f : df * inv;
    if (a) a[ax] = held ? 0.0f : ddf * inv * inv;
  }
  return true;
}
