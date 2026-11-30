#include "systime.h"

static volatile uint32_t s_ms;
static volatile uint32_t s_cyc_hi, s_cyc_last; /* 64-bit extension of CYCCNT */
static volatile uint32_t s_tick_stamp;
static volatile uint32_t s_seq;                 /* bumped by every tick (seqlock) */

void systime_init(void) {
  DEMCR |= DEMCR_TRCENA; /* the DWT only counts with trace enabled */
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA;
}

void systime_tick(void) {
  const uint32_t now = DWT->CYCCNT;
  /* SysTick counts LOAD..0 and fires on reaching 0: it has been running LOAD - VAL + 1
     cycles since then. */
  const uint32_t since = SYSTICK->LOAD - SYSTICK->VAL + 1u;
  s_seq = s_seq + 1u;
  if (now < s_cyc_last) s_cyc_hi = s_cyc_hi + 1u; /* ticks come far more often than wraps */
  s_cyc_last = now;
  s_tick_stamp = now - since;
  s_ms = s_ms + 1u;
  s_seq = s_seq + 1u;
}

uint32_t systime_ms(void) { return s_ms; }

uint32_t systime_last_tick_cycles(void) { return s_tick_stamp; }

uint64_t systime_cycles64(void) {
  uint32_t seq, hi, last, lo;
  do {
    seq = s_seq;
    hi = s_cyc_hi;
    last = s_cyc_last;
    lo = DWT->CYCCNT;
  } while ((seq & 1u) != 0 || seq != s_seq);
  if (lo < last) ++hi; /* wrapped since the last tick, not yet counted */
  return ((uint64_t)hi << 32) | lo;
}
