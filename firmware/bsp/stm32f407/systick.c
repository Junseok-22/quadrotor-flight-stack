/* SysTick as the 1 kHz tick for bare-metal apps. Not linked under FreeRTOS, whose port
 * installs its own SysTick_Handler. */
#include "systime.h"

void SysTick_Handler(void) { systime_tick(); }

void systick_start(uint32_t hclk_hz) {
  SYSTICK->LOAD = hclk_hz / 1000u - 1u;
  SYSTICK->VAL = 0;
  SYSTICK->CTRL = SYSTICK_CTRL_CLKSOURCE | SYSTICK_CTRL_TICKINT | SYSTICK_CTRL_ENABLE;
}

void systime_delay_ms(uint32_t ms) {
  const uint32_t t0 = systime_ms();
  while (systime_ms() - t0 < ms) __asm volatile("wfi");
}
