#ifndef SYSTIME_H
#define SYSTIME_H
/* Time base: a millisecond counter advanced by the 1 kHz tick, and the DWT cycle counter
 * (HCLK cycles), extended to 64 bits.
 *
 * The tick source is the caller's: bare-metal apps start SysTick with systick_start()
 * (systick.c); under FreeRTOS the kernel owns SysTick and its tick hook calls
 * systime_tick(). */
#include <stdint.h>

#include "stm32f4.h"

void systime_init(void);   /* enable the DWT cycle counter */
void systime_tick(void);   /* call once per 1 ms tick, from the tick interrupt */

uint32_t systime_ms(void); /* wraps after 49.7 days */
static inline uint32_t systime_cycles(void) { return DWT->CYCCNT; } /* wraps every 25.6 s */
uint64_t systime_cycles64(void);                                    /* never wraps in practice */

/* DWT time of the most recent tick event (the SysTick counter reaching zero), so a task
 * released by that tick can measure its release latency. */
uint32_t systime_last_tick_cycles(void);

/* ---- Bare-metal tick (systick.c; not linked under an RTOS) ---- */
void systick_start(uint32_t hclk_hz);
void systime_delay_ms(uint32_t ms); /* sleeps (WFI) between ticks */

#endif /* SYSTIME_H */
