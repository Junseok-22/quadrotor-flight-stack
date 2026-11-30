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
#include <stdint.h>

#include "loop_stats.h"

typedef enum { LOOP_RATE, LOOP_ATTITUDE, LOOP_POSITION, LOOP_COUNT } loop_id_t;

typedef struct {
  const char *name;
  uint32_t hz;
  uint32_t stack_words;
} loop_info_t;

const loop_info_t *flight_loop_info(loop_id_t id);
void flight_loops_start(void);
/* Snapshot loop id's timing window and start a new one (short critical section). */
void flight_loops_take_stats(loop_id_t id, loop_report_t *r);

#endif /* FLIGHT_LOOPS_H */
