#ifndef FLIGHT_LOOPS_H
#define FLIGHT_LOOPS_H
/* The three flight-control loops as FreeRTOS tasks, released by the 1 kHz kernel tick:
 *   rate      1000 Hz  rate PID + mixer             (priority 6)
 *   attitude   250 Hz  quaternion attitude P        (priority 5)
 *   position    50 Hz  position P / velocity PI     (priority 4)
 *   baro        25 Hz  barometer read + altitude     (priority 3)
 * They pass data through single-slot mailboxes (a length-1 queue written with
 * xQueueOverwrite and read with xQueuePeek): a loop always sees the latest output of the
 * slower loop above it and never blocks on it. Each iteration's release, start and end
 * times go into loop_stats. */
#include <stdbool.h>
#include <stdint.h>

#include "loop_stats.h"
#include "lps25hb.h"
#include "lsm6dso.h"

typedef enum { LOOP_RATE, LOOP_ATTITUDE, LOOP_POSITION, LOOP_BARO, LOOP_COUNT } loop_id_t;

typedef struct {
  lps25hb_sample_t s;
  float altitude_m; /* above the reference pressure (the first reading, or the last zero) */
  float p0_pa;
} baro_out_t;

typedef struct {
  const char *name;
  uint32_t hz;
  uint32_t stack_words;
} loop_info_t;

const loop_info_t *flight_loop_info(loop_id_t id);
/* imu: a configured LSM6DSO the rate loop reads every iteration, or NULL to run without
 * one (gyro reads as zero). baro: a configured LPS25HB, or NULL. Attitude and position
 * still use a synthetic hover state until the estimator exists. */
void flight_loops_start(lsm6dso_t *imu, lps25hb_t *baro);
/* Latest sensor outputs; false if there are none yet. */
bool flight_loops_imu_sample(lsm6dso_sample_t *out);
bool flight_loops_baro_sample(baro_out_t *out);
/* Take the next barometer reading as altitude zero. */
void flight_loops_baro_zero(void);

/* Hardware-in-the-loop check that the drivers read what the simulator fed the emulated
 * sensors: the largest difference between the gyro read over SPI and the frame's copy,
 * and between the barometer altitude and the true altitude change since its reference. */
typedef struct {
  uint32_t imu_samples, baro_samples;
  float gyro_diff_max_dps;
  float gyro_step_max_dps;   /* largest change of the frame gyro between steps */
  float baro_alt_err_max_m;
} hil_sensor_check_t;
void flight_loops_hil_check(hil_sensor_check_t *out);
/* Snapshot loop id's timing window and start a new one (short critical section). */
void flight_loops_take_stats(loop_id_t id, loop_report_t *r);

/* The rotor the failure detector declared failed (and the SENSOR frame it was declared
 * at), or -1. In the loop only. */
int flight_loops_rotor_failure(uint32_t *at_seq);

#endif /* FLIGHT_LOOPS_H */
