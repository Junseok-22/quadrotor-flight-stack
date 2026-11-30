#ifndef SYSTIME_H
#define SYSTIME_H
/* Time base: SysTick at 1 kHz (millisecond counter) and the DWT cycle counter. */
#include <stdint.h>

#include "stm32f4.h"

void systime_init(uint32_t hclk_hz);
uint32_t systime_ms(void);                 /* wraps after 49.7 days */
void systime_delay_ms(uint32_t ms);        /* sleeps (WFI) between ticks */
static inline uint32_t systime_cycles(void) { return DWT->CYCCNT; } /* wraps every 25.6 s */

#endif /* SYSTIME_H */
