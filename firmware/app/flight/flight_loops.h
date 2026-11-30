#ifndef FLIGHT_LOOPS_H
#define FLIGHT_LOOPS_H
/* The three flight-control loops as FreeRTOS tasks, released by the 1 kHz kernel tick:
 *   rate      1000 Hz  rate PID + mixer             (priority 6)
 *   attitude   250 Hz  quaternion attitude P        (priority 5)
 *   position    50 Hz  position P / velocity PI     (priority 4)
 * They pass data through single-slot mailboxes (a length-1 queue written with
 * xQueueOverwrite and read with xQueuePeek): a loop always sees the latest output of the
 * slower loop above it and never blocks on it. Each iteration's release, start and end
 * times go into loop_stats. */
#include <stdbool.h>
#include <stdint.h>

#include "loop_stats.h"
#include "lsm6dso.h"

typedef enum { LOOP_RATE, LOOP_ATTITUDE, LOOP_POSITION, LOOP_COUNT } loop_id_t;

typedef struct {
  const char *name;
  uint32_t hz;
  uint32_t stack_words;
} loop_info_t;

const loop_info_t *flight_loop_info(loop_id_t id);
/* imu: a configured LSM6DSO the rate loop reads every iteration, or NULL to run without
 * one (gyro reads as zero). Attitude and position still use a synthetic hover state
 * until the estimator exists. */
void flight_loops_start(lsm6dso_t *imu);
/* Latest IMU sample (body frame); false if there is none. */
bool flight_loops_imu_sample(lsm6dso_sample_t *out);
/* Snapshot loop id's timing window and start a new one (short critical section). */
void flight_loops_take_stats(loop_id_t id, loop_report_t *r);

#endif /* FLIGHT_LOOPS_H */
