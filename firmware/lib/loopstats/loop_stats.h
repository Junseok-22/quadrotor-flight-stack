#ifndef LOOP_STATS_H
#define LOOP_STATS_H
/* Timing statistics for a periodic control loop, from cycle-counter timestamps.
 *
 * Per iteration the loop records three times (32-bit cycle counts; wrap-around is fine):
 *   release  when it should have started (the tick that released it)
 *   start    when its code started running
 *   end      when it finished
 * and the module accumulates, over a reporting window:
 *   period   start-to-start time, and jitter = period - nominal (RMS and max |.|)
 *   latency  release -> start (interrupt entry, kernel, context switch)
 *   exec     start -> end
 *   misses   iterations whose period exceeded 1.5 x nominal or whose exec exceeded nominal
 * Portable C (no RTOS or hardware dependency) so it is unit-tested on the host. Not
 * thread-safe: the owner records, and a reader takes a snapshot inside a critical section. */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t nominal; /* nominal period [cycles] */
  uint32_t last_start;
  bool primed;
  /* window */
  uint32_t n, n_period, misses;
  uint32_t period_min, period_max, jitter_max, latency_max, exec_max;
  uint64_t period_sum, jitter_sq_sum, latency_sum, exec_sum;
  /* since init */
  uint32_t total_n, total_misses, total_jitter_max, total_latency_max, total_exec_max;
} loop_stats_t;

typedef struct {
  uint32_t n;                     /* iterations in the window */
  uint32_t misses, total_misses;
  float period_mean, period_min, period_max; /* [cycles] */
  float jitter_rms, jitter_max;              /* |period - nominal| [cycles] */
  float latency_mean, latency_max;
  float exec_mean, exec_max;
  float total_jitter_max, total_latency_max, total_exec_max;
} loop_report_t;

void loop_stats_init(loop_stats_t *s, uint32_t nominal_cycles);
void loop_stats_record(loop_stats_t *s, uint32_t release, uint32_t start, uint32_t end);
/* Fill *r from the current window and start a new one. */
void loop_stats_take(loop_stats_t *s, loop_report_t *r);

#ifdef __cplusplus
}
#endif

#endif /* LOOP_STATS_H */
