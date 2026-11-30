#include "systime.h"

static volatile uint32_t s_ms;

void SysTick_Handler(void) { s_ms = s_ms + 1u; }

void systime_init(uint32_t hclk_hz) {
  SYSTICK->LOAD = hclk_hz / 1000u - 1u;
  SYSTICK->VAL = 0;
  SYSTICK->CTRL = SYSTICK_CTRL_CLKSOURCE | SYSTICK_CTRL_TICKINT | SYSTICK_CTRL_ENABLE;

  DEMCR |= DEMCR_TRCENA; /* the DWT only counts with trace enabled */
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA;
}

uint32_t systime_ms(void) { return s_ms; }

void systime_delay_ms(uint32_t ms) {
  const uint32_t t0 = s_ms;
  while (s_ms - t0 < ms) __asm volatile("wfi");
}
