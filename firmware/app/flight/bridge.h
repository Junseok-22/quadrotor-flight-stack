#ifndef BRIDGE_H
#define BRIDGE_H
/* The firmware end of the simulator bridge (protocol: bridge_proto.h) on USART3.
 *
 * The receive interrupt wakes the bridge task at every frame delimiter; the task decodes
 * the frames, keeps the latest SENSOR frame with the DWT time it arrived, and wakes the
 * rate task, which in hardware-in-the-loop mode runs once per SENSOR frame (as a real
 * flight controller runs on its gyro's data-ready interrupt) and answers each with a
 * MOTOR frame. With no simulator attached nothing is sent and the loops run as before. */
#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "bridge_proto.h"
#include "task.h"

typedef struct {
  uint32_t frames_rx, crc_errors, bad_frames, overflows, rx_dropped, seq_gaps;
  uint32_t uart_overruns; /* bytes the USART lost because the receive interrupt came late */
  uint32_t traj_uploads, traj_errors; /* complete trajectories received; malformed segments */
  uint32_t frames_tx, tx_dropped_bytes;
  uint32_t rx_frame_us_max;  /* first byte to delimiter: the frame's time on the wire */
  uint32_t wake_us_max;      /* delimiter interrupt to decoded frame */
} bridge_stats_t;

/* rate_task: woken (task notification) for every SENSOR frame. */
void bridge_start(TaskHandle_t rate_task);
/* A SENSOR frame arrived within the last 100 ms. */
bool bridge_active(void);
/* Latest SENSOR frame and the DWT time it was decoded; false if none yet. */
bool bridge_latest(bridge_sensor_t *out, uint32_t *arrival_cycles);
void bridge_send_motor(uint32_t sensor_seq, const float rotor_cmd[4], uint8_t flags);
/* Telemetry for the ground station; from the same task as bridge_send_motor (the
   transmit ring has one producer). */
void bridge_send_telem(const bridge_telem_t *t);
void bridge_get_stats(bridge_stats_t *s);
/* The last complete trajectory uploaded (TRAJ messages), or NULL. */
#include "qr_traj.h"
const qr_traj_t *bridge_trajectory(void);

#endif /* BRIDGE_H */
