#ifndef BRIDGE_PROTO_H
#define BRIDGE_PROTO_H
/* Hardware-in-the-loop bridge protocol between the simulator and the flight firmware.
 *
 * Shared by both ends (portable C, also compiled into the C++ simulator). On the wire a
 * frame is COBS(payload) followed by 0x00; COBS removes every 0x00 from the payload, so
 * the delimiter always marks a frame boundary and a receiver resynchronises at the next
 * one after any corruption. The payload is
 *     type (u8) | body | crc16 (u16)
 * with the CRC-16/CCITT-FALSE of type and body. All multi-byte fields are little-endian
 * and floats are IEEE-754 binary32, encoded byte by byte so both ends agree whatever
 * their own layout. A frame whose length doesn't match its type is rejected.
 *
 * Messages:
 *   SENSOR  simulator -> firmware, one per simulation step: IMU, barometer, magnetometer,
 *           GPS (when a fix arrives), and the true state (attitude, position, velocity),
 *           which the firmware flies on unless it estimates, and otherwise reports its
 *           estimation error against.
 *   MOTOR   firmware -> simulator, one per rate-loop iteration: rotor speed commands and
 *           the sequence number of the SENSOR frame they were computed from.
 *   TELEM   firmware -> ground station, 50 Hz: the estimate and its uncertainty, the
 *           biases, the setpoint, the rotor commands, estimator and loop health. On the
 *           bridge link in the loop; on a telemetry radio in flight.
 *   TRUTH   simulator -> ground station: the true state and the reference, which only a
 *           simulation has, for the ground station to show beside the estimate.
 *   TRAJ    ground -> firmware: one segment of a piecewise-polynomial trajectory
 *           (control/include/qr_traj.h), flown from the moment of arming, relative to
 *           home. A trajectory is complete when segment count-1 has arrived. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
  BRIDGE_MSG_SENSOR = 0x01,
  BRIDGE_MSG_MOTOR = 0x02,
  BRIDGE_MSG_TELEM = 0x03,
  BRIDGE_MSG_TRUTH = 0x04,
  BRIDGE_MSG_TRAJ = 0x05
};

#define BRIDGE_SENSOR_IMU (1u << 0)  /* gyro and accel valid */
#define BRIDGE_SENSOR_BARO (1u << 1) /* pressure and temperature valid */
#define BRIDGE_SENSOR_TRUTH (1u << 2) /* q, pos, vel valid */
/* The IMU and barometer values are also in the emulated sensors: read them through the
   drivers (the frame's copies serve as a check). */
#define BRIDGE_SENSOR_PERIPH (1u << 3)
#define BRIDGE_SENSOR_MAG (1u << 4)   /* mag valid (a new sample) */
#define BRIDGE_SENSOR_GPS (1u << 5)   /* gps_pos, gps_vel, gps_age valid (a new fix) */
/* Before the flight: the vehicle held at its start (the estimator converges; the
   simulator ignores the motor commands). The first frame without it arms. */
#define BRIDGE_SENSOR_PREFLIGHT (1u << 6)

typedef struct {
  uint32_t seq;           /* simulation step */
  uint64_t time_us;       /* simulation time */
  float gyro[3];          /* body rate [rad/s], body FLU */
  float accel[3];         /* specific force [m/s^2], body FLU */
  float pressure_pa, baro_temp_c;
  float q[4];             /* true attitude, body -> world, Hamilton [w x y z] */
  float pos[3], vel[3];   /* true position [m] and velocity [m/s], world ENU */
  float mag[3];           /* magnetic field [uT], body FLU */
  float gps_pos[3], gps_vel[3]; /* GPS fix, world ENU [m], [m/s] */
  float gps_age;          /* how long before this frame the fix was valid [s] */
  uint8_t flags;          /* BRIDGE_SENSOR_* */
} bridge_sensor_t;

/* MOTOR flags: the rotor-failure detector (control/qr_fdi) has declared a rotor failed;
   which one is in bits 1-2. */
#define BRIDGE_MOTOR_ROTOR_FAILED (1u << 0)
#define BRIDGE_MOTOR_FAILED_ROTOR(flags) (((flags) >> 1) & 3u)

typedef struct {
  uint32_t seq;           /* firmware frame counter */
  uint32_t sensor_seq;    /* SENSOR frame these commands were computed from */
  float rotor_cmd[4];     /* [rad/s], rotor order FL, FR, RR, RL */
  uint8_t flags;
} bridge_motor_t;

#define BRIDGE_TELEM_RUNNING (1u << 0) /* estimator started */
#define BRIDGE_TELEM_ARMED (1u << 1)   /* home set, flying on the estimate */

typedef struct {
  uint32_t seq;           /* telemetry counter */
  uint64_t time_us;       /* the SENSOR time it describes */
  float pos[3], vel[3];   /* estimate, world ENU [m], [m/s] */
  float q[4];             /* estimate, body -> world */
  float pos_sigma[3];     /* 1-sigma per axis [m] */
  float att_sigma[3];     /* 1-sigma per body axis [rad] */
  float gyro_bias[3];     /* [rad/s] */
  float accel_bias[3];    /* [m/s^2] */
  float pos_sp[3];        /* position setpoint, world [m] */
  float rotor_cmd[4];     /* [rad/s] */
  uint16_t rate_exec_us;  /* longest rate-loop step since the last TELEM */
  uint16_t est_step_us;   /* longest estimator step since the last TELEM */
  uint8_t est_status;     /* BRIDGE_TELEM_* */
  uint8_t rejected;       /* measurement components gated out since the last TELEM (saturating) */
  uint8_t flags;
} bridge_telem_t;

typedef struct {
  uint64_t time_us;
  float pos[3], vel[3], q[4]; /* true state */
  float ref[3];               /* the reference, world [m] */
} bridge_truth_t;

#define BRIDGE_TRAJ_PERIODIC (1u << 0)

typedef struct {
  uint8_t index, count; /* this segment, of how many */
  uint8_t flags;        /* BRIDGE_TRAJ_* */
  float duration;       /* [s] */
  float c[3][8];        /* per axis, in normalized time (qr_traj_seg_t) */
} bridge_traj_t;

typedef struct {
  uint8_t type; /* BRIDGE_MSG_* */
  union {
    bridge_sensor_t sensor;
    bridge_motor_t motor;
    bridge_telem_t telem;
    bridge_truth_t truth;
    bridge_traj_t traj;
  } u;
} bridge_msg_t;

#define BRIDGE_SENSOR_BODY 125u
#define BRIDGE_MOTOR_BODY 25u
#define BRIDGE_TELEM_BODY 135u
#define BRIDGE_TRUTH_BODY 60u
#define BRIDGE_TRAJ_BODY 103u
#define BRIDGE_MAX_BODY 135u
#define BRIDGE_MAX_PAYLOAD (1u + BRIDGE_MAX_BODY + 2u)
/* COBS adds one byte per 254 (and one up front); plus the delimiter. */
#define BRIDGE_MAX_FRAME (BRIDGE_MAX_PAYLOAD + BRIDGE_MAX_PAYLOAD / 254u + 2u)

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR. */
uint16_t bridge_crc16(const uint8_t *data, size_t n);

/* COBS. encode writes at most n + n/254 + 1 bytes (no delimiter) and returns the count.
 * decode returns the decoded length, or 0 for malformed input or too little room. */
size_t bridge_cobs_encode(const uint8_t *in, size_t n, uint8_t *out);
size_t bridge_cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap);

/* Whole frames, delimiter included; returns the length (<= BRIDGE_MAX_FRAME) or 0 if
 * cap is too small. */
size_t bridge_encode_sensor(const bridge_sensor_t *m, uint8_t *out, size_t cap);
size_t bridge_encode_motor(const bridge_motor_t *m, uint8_t *out, size_t cap);
size_t bridge_encode_telem(const bridge_telem_t *m, uint8_t *out, size_t cap);
size_t bridge_encode_truth(const bridge_truth_t *m, uint8_t *out, size_t cap);
size_t bridge_encode_traj(const bridge_traj_t *m, uint8_t *out, size_t cap);

/* Byte-stream decoder: feed received bytes one at a time. */
typedef struct {
  uint8_t buf[BRIDGE_MAX_FRAME];
  size_t n;
  bool overflow;
  uint32_t frames;       /* valid frames */
  uint32_t crc_errors;   /* well-formed but CRC mismatch */
  uint32_t bad_frames;   /* COBS error, wrong length for the type, unknown type */
  uint32_t overflows;    /* runs of bytes longer than any frame (lost delimiter) */
} bridge_decoder_t;

void bridge_decoder_init(bridge_decoder_t *d);
/* Returns true when this byte completed a valid frame, which is then in *out. */
bool bridge_decoder_push(bridge_decoder_t *d, uint8_t byte, bridge_msg_t *out);

#ifdef __cplusplus
}
#endif

#endif /* BRIDGE_PROTO_H */
