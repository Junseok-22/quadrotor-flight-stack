#include "loop_stats.h"

#include <math.h>
#include <string.h>

static uint32_t umax(uint32_t a, uint32_t b) { return a > b ? a : b; }

static void reset_window(loop_stats_t *s) {
  s->n = s->n_period = s->misses = 0;
  s->period_min = UINT32_MAX;
  s->period_max = s->jitter_max = s->latency_max = s->exec_max = 0;
  s->period_sum = s->jitter_sq_sum = s->latency_sum = s->exec_sum = 0;
}

void loop_stats_init(loop_stats_t *s, uint32_t nominal_cycles) {
  memset(s, 0, sizeof *s);
  s->nominal = nominal_cycles;
  reset_window(s);
}

void loop_stats_record(loop_stats_t *s, uint32_t release, uint32_t start, uint32_t end) {
  const uint32_t latency = start - release, exec = end - start; /* modulo 2^32 */
  bool miss = exec > s->nominal;
  if (s->primed) {
    const uint32_t period = start - s->last_start;
    const uint32_t jitter = period > s->nominal ? period - s->nominal : s->nominal - period;
    if (period > s->nominal + s->nominal / 2u) miss = true;
    if (period < s->period_min) s->period_min = period;
    s->period_max = umax(s->period_max, period);
    s->jitter_max = umax(s->jitter_max, jitter);
    s->total_jitter_max = umax(s->total_jitter_max, jitter);
    s->period_sum += period;
    s->jitter_sq_sum += (uint64_t)jitter * jitter;
    ++s->n_period;
  }
  s->primed = true;
  s->last_start = start;

  ++s->n;
  ++s->total_n;
  s->latency_max = umax(s->latency_max, latency);
  s->exec_max = umax(s->exec_max, exec);
  s->total_latency_max = umax(s->total_latency_max, latency);
  s->total_exec_max = umax(s->total_exec_max, exec);
  s->latency_sum += latency;
  s->exec_sum += exec;
  if (miss) {
    ++s->misses;
    ++s->total_misses;
  }
}

void loop_stats_take(loop_stats_t *s, loop_report_t *r) {
  memset(r, 0, sizeof *r);
  r->n = s->n;
  r->misses = s->misses;
  r->total_misses = s->total_misses;
  if (s->n_period > 0) {
    const float np = (float)s->n_period;
    r->period_mean = (float)s->period_sum / np;
    r->period_min = (float)s->period_min;
    r->period_max = (float)s->period_max;
    r->jitter_rms = sqrtf((float)s->jitter_sq_sum / np);
    r->jitter_max = (float)s->jitter_max;
  }
  if (s->n > 0) {
    const float n = (float)s->n;
    r->latency_mean = (float)s->latency_sum / n;
    r->latency_max = (float)s->latency_max;
    r->exec_mean = (float)s->exec_sum / n;
    r->exec_max = (float)s->exec_max;
  }
  r->total_jitter_max = (float)s->total_jitter_max;
  r->total_latency_max = (float)s->total_latency_max;
  r->total_exec_max = (float)s->total_exec_max;
  reset_window(s);
}
