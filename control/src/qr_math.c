#include "qr_math.h"

#include <math.h>

float qr_v3_dot(const float a[3], const float b[3]) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

void qr_v3_cross(const float a[3], const float b[3], float out[3]) {
  const float x = a[1] * b[2] - a[2] * b[1];
  const float y = a[2] * b[0] - a[0] * b[2];
  const float z = a[0] * b[1] - a[1] * b[0];
  out[0] = x;
  out[1] = y;
  out[2] = z;
}

float qr_v3_norm(const float a[3]) { return sqrtf(qr_v3_dot(a, a)); }

void qr_quat_to_rot(const float q[4], float R[9]) {
  const float w = q[0], x = q[1], y = q[2], z = q[3];
  R[0] = 1.0f - 2.0f * (y * y + z * z);
  R[1] = 2.0f * (x * y - w * z);
  R[2] = 2.0f * (x * z + w * y);
  R[3] = 2.0f * (x * y + w * z);
  R[4] = 1.0f - 2.0f * (x * x + z * z);
  R[5] = 2.0f * (y * z - w * x);
  R[6] = 2.0f * (x * z - w * y);
  R[7] = 2.0f * (y * z + w * x);
  R[8] = 1.0f - 2.0f * (x * x + y * y);
}

void qr_rot_to_quat(const float R[9], float q[4]) {
  /* Shepperd's method: pick the largest of w, x, y, z to divide by. */
  const float tr = R[0] + R[4] + R[8];
  float s;
  if (tr > 0.0f) {
    s = 2.0f * sqrtf(tr + 1.0f);
    q[0] = 0.25f * s;
    q[1] = (R[7] - R[5]) / s;
    q[2] = (R[2] - R[6]) / s;
    q[3] = (R[3] - R[1]) / s;
  } else if (R[0] > R[4] && R[0] > R[8]) {
    s = 2.0f * sqrtf(1.0f + R[0] - R[4] - R[8]);
    q[0] = (R[7] - R[5]) / s;
    q[1] = 0.25f * s;
    q[2] = (R[1] + R[3]) / s;
    q[3] = (R[2] + R[6]) / s;
  } else if (R[4] > R[8]) {
    s = 2.0f * sqrtf(1.0f + R[4] - R[0] - R[8]);
    q[0] = (R[2] - R[6]) / s;
    q[1] = (R[1] + R[3]) / s;
    q[2] = 0.25f * s;
    q[3] = (R[5] + R[7]) / s;
  } else {
    s = 2.0f * sqrtf(1.0f + R[8] - R[0] - R[4]);
    q[0] = (R[3] - R[1]) / s;
    q[1] = (R[2] + R[6]) / s;
    q[2] = (R[5] + R[7]) / s;
    q[3] = 0.25f * s;
  }
  float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (q[0] < 0.0f) n = -n;
  for (int i = 0; i < 4; ++i) q[i] /= n;
}

bool qr_rot_from_b3_yaw(const float b3[3], float yaw, float R[9]) {
  const float b1c[3] = {cosf(yaw), sinf(yaw), 0.0f};
  float b2[3], b1[3];
  qr_v3_cross(b3, b1c, b2);
  const float n = qr_v3_norm(b2);
  if (n < 1e-6f) return false;
  for (int i = 0; i < 3; ++i) b2[i] /= n;
  qr_v3_cross(b2, b3, b1);
  for (int r = 0; r < 3; ++r) {
    R[3 * r + 0] = b1[r];
    R[3 * r + 1] = b2[r];
    R[3 * r + 2] = b3[r];
  }
  return true;
}

bool qr_force_limit(float F[3], float tilt_max, float fz_min, float f_max) {
  bool limited = false;
  if (F[2] < fz_min) {
    F[2] = fz_min;
    limited = true;
  }
  const float xy = sqrtf(F[0] * F[0] + F[1] * F[1]);
  const float xy_max = F[2] * tanf(tilt_max);
  if (xy > xy_max) {
    F[0] *= xy_max / xy;
    F[1] *= xy_max / xy;
    limited = true;
  }
  const float n = qr_v3_norm(F);
  if (n > f_max) {
    for (int i = 0; i < 3; ++i) F[i] *= f_max / n;
    limited = true;
  }
  return limited;
}

bool qr_vel_limit(float v[3], float vmax_xy, float vmax_z) {
  float scale = 1.0f;
  const float xy = sqrtf(v[0] * v[0] + v[1] * v[1]), z = fabsf(v[2]);
  if (xy > vmax_xy) scale = vmax_xy / xy;
  if (z * scale > vmax_z) scale = vmax_z / z;
  if (scale >= 1.0f) return false;
  for (int i = 0; i < 3; ++i) v[i] *= scale;
  return true;
}

float qr_thrust_along_body_z(const float F[3], const float q[4]) {
  const float w = q[0], x = q[1], y = q[2], z = q[3];
  const float b3[3] = {2.0f * (x * z + w * y), 2.0f * (y * z - w * x),
                       1.0f - 2.0f * (x * x + y * y)};
  return qr_v3_dot(F, b3);
}
