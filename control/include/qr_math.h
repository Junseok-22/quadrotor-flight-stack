#ifndef QR_MATH_H
#define QR_MATH_H
/* Small rotation helpers for the controllers. Single precision, no heap.
 * Quaternions: Hamilton [w, x, y, z], body -> world.
 * Rotation matrices: row-major float[9], R[3*row + col]; columns are the body axes in world. */
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

float qr_v3_dot(const float a[3], const float b[3]);
void qr_v3_cross(const float a[3], const float b[3], float out[3]);
float qr_v3_norm(const float a[3]);

void qr_quat_to_rot(const float q[4], float R[9]);
void qr_rot_to_quat(const float R[9], float q[4]); /* returns w >= 0 */

/* Attitude with body z along unit vector b3 and heading `yaw` (body x projected on the
 * horizontal plane points along yaw). Returns false if b3 is (near) horizontal and
 * parallel to the heading, in which case R is left unchanged. */
bool qr_rot_from_b3_yaw(const float b3[3], float yaw, float R[9]);

/* Limit a desired world-frame force: vertical part >= fz_min, tilt from vertical
 * <= tilt_max (horizontal part scaled down, altitude keeps priority), magnitude
 * <= f_max. Returns true if anything was limited. */
bool qr_force_limit(float F[3], float tilt_max, float fz_min, float f_max);

/* Limit a world velocity setpoint to |v_xy| <= vmax_xy and |v_z| <= vmax_z by scaling
 * the whole vector, so its direction (and a straight path to a waypoint) is kept.
 * Returns true if it was limited. */
bool qr_vel_limit(float v[3], float vmax_xy, float vmax_z);

/* Component of world force F along the body z axis of attitude q. */
float qr_thrust_along_body_z(const float F[3], const float q[4]);

#ifdef __cplusplus
}
#endif

#endif /* QR_MATH_H */
